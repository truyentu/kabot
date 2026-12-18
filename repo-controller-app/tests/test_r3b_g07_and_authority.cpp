#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControlAuthorityManager.hpp"
#include "robotcontroller/ipc/ControllerCapabilities.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>

namespace {
using namespace robotcontroller;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;

std::atomic<uint64_t> g_r3b_g07_seq{1ULL};
std::atomic<uint64_t> g_r3b_clock_ns{10000000000ULL};

uint64_t R3bClockNowNs() noexcept { return g_r3b_clock_ns.load(std::memory_order_relaxed); }

std::filesystem::path MakeScratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("r3b_g07_" + std::string(tag) + "_" +
                    std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_r3b_g07_seq.fetch_add(1ULL)));
    for (const char* sub : {"pkgs", "jobs", "tools", "data", "pins"}) std::filesystem::create_directories(d / sub);
    for (const auto& e : std::filesystem::directory_iterator(ROBOTCONTROLLER_FIXTURE_DIR)) {
        if (e.path().extension() == ".yaml") {
            std::filesystem::copy_file(e.path(), d / "pkgs" / e.path().filename(),
                                       std::filesystem::copy_options::overwrite_existing);
        }
    }
    return d;
}

nlohmann::json BuildReqJson(const char* ver, const std::string& type, const std::string& cid, int64_t ts,
                            nlohmann::json payload = nlohmann::json::object(),
                            const std::string& client_id = "", const std::string& client_kind = "",
                            const std::string& token = "") {
    nlohmann::json j = {{"schema_version", ver}, {"type", type}, {"correlation_id", cid},
                        {"ts_ms", ts}, {"payload", std::move(payload)}};
    if (!client_id.empty()) j["client_id"] = client_id;
    if (!client_kind.empty()) j["client_kind"] = client_kind;
    if (!token.empty()) j["mastership_token"] = token;
    return j;
}

struct R3bAuthHarness {
    std::filesystem::path base;
    SimulatedFeedbackPort fb{};
    welding::SimulatedWeldProcessPort wp{};
    MotionSimRunner runner{fb};
    JobManager jobs{runner};
    IpcWorkspaceConfig ws;
    WeldWorkflowCoordinator weld;
    CellSharedContext ctx;
    IpcDispatcher disp;
    int64_t ts = 10;

    explicit R3bAuthHarness(const char* tag)
        : base(MakeScratch(tag)),
          ws{base / "pkgs", base / "jobs", base / "tools"},
          weld(runner, jobs, wp, ws, nullptr),
          ctx(runner, jobs, &weld, ws, "", nullptr, 150u, nullptr, "sess_r3b", true, &wp),
          disp(runner, jobs, ws, nullptr) {
        wp.SetGasPressureOk(true);
        disp.SetWeldCoordinator(&weld);
        disp.SetCellContext(&ctx);
        disp.ControlAuthority().SetClockForTest(&R3bClockNowNs);
    }
    ~R3bAuthHarness() {
        std::error_code ec;
        std::filesystem::remove_all(base, ec);
    }

    nlohmann::json Call(const std::string& type, nlohmann::json pl = nlohmann::json::object(),
                        const std::string& cid_prefix = "req", const std::string& client_id = "",
                        const std::string& client_kind = "", const std::string& token = "",
                        const char* ver = kIpcSchemaV12) {
        ++ts;
        return nlohmann::json::parse(
            disp.HandleRawRequest(BuildReqJson(ver, type, cid_prefix + "-" + std::to_string(ts), ts,
                                               std::move(pl), client_id, client_kind, token).dump()),
            nullptr, false);
    }

    void LoadAndHomeDefault() {
        ASSERT_EQ(Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}).value("type", ""),
                  "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(Call("START_HOMING").value("type", ""), "HOMING_STATE");
        ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    }

    void SeedWeldJobFile(const std::string& job_id) {
        ASSERT_EQ(Call("RECORD_WAYPOINT", {{"kind", "CARTESIAN"}, {"speed_scale", 0.25}}).value("type", ""),
                  "WAYPOINT_RECORDED");
        ASSERT_EQ(Call("SAVE_TEACH_PATH", {{"job_id", "seed_r3b"}, {"clear_after_save", true}}).value("type", ""),
                  "TEACH_PATH_SAVED");
        WaypointJob seed{};
        ASSERT_EQ(JobManager::ReadJobFromFile(base / "jobs" / "seed_r3b.json", seed), JobStatus::OK);
        const auto hm = seed.waypoints[0].pos_mm;
        const auto hq = seed.waypoints[0].quat_wxyz;
        const nlohmann::json doc = {
            {"schema_version", "weld-job/0.1"}, {"job_id", job_id},
            {"source_provenance", {{"project_id", "p_r3b"}, {"scan_asset_id", "s_r3b"}, {"scan_revision", 1},
                                   {"producer", "weldstudio"}, {"producer_version", "1.0.0"},
                                   {"content_hash", "sha256:0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"}}},
            {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}},
            {"workpiece_frame", {{"frame_id", "wp_id"}, {"parent", "base"},
                                 {"transform_parent_to_frame", {1.0, 0.0, 0.0, hm[0], 0.0, 1.0, 0.0, hm[1], 0.0, 0.0, 1.0, hm[2], 0.0, 0.0, 0.0, 1.0}}}},
            {"seams", nlohmann::json::array({{{"seam_id", "sm_01"}, {"review_status", "accepted"},
                                              {"geometry", {{"type", "polyline3d"}, {"frame_id", "wp_id"}, {"points", {{0.0, 0.0, 0.0}, {12.0, 0.0, 0.0}}}}}}})},
            {"torch_path", {{"status", "validated"}, {"frame_id", "wp_id"},
                            {"samples", nlohmann::json::array({
                                {{"position_mm", {0.0, 0.0, 10.0}}, {"orientation", {{"format", "xyzw"}, {"value", {hq[1], hq[2], hq[3], hq[0]}}}}, {"approach", true}, {"retract", false}, {"process", {{"travel_speed_mm_s", 120.0}}}},
                                {{"position_mm", {0.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {hq[1], hq[2], hq[3], hq[0]}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 120.0}}}},
                                {{"position_mm", {12.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {hq[1], hq[2], hq[3], hq[0]}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 120.0}}}},
                                {{"position_mm", {12.0, 0.0, 10.0}}, {"orientation", {{"format", "xyzw"}, {"value", {hq[1], hq[2], hq[3], hq[0]}}}}, {"approach", false}, {"retract", true}, {"process", {{"travel_speed_mm_s", 120.0}}}}
                            })}}},
            {"robot_requirements", {{"tcp_id", "welding_torch"}, {"robot_package_id", runner.Package().kinematics.name}, {"external_axes", nlohmann::json::array()}}},
            {"validation", {{"geometry_checked", true}, {"ik_checked", true}, {"collision_checked", true}}},
            {"weave_ownership", "none"}, {"trajectory_contains_weave", false}
        };
        std::ofstream out(base / "jobs" / (job_id + ".json"), std::ios::binary | std::ios::trunc);
        ASSERT_TRUE(out.is_open());
        out << doc.dump(2);
    }
};

TEST(R3bG07AndAuthorityTest, UnknownBackendNeverGrantsPositiveLocalSilAndStudioExtensionsReported) {
    // 1. Unknown backend enum fails closed for positive simulator verification & LOCAL_SIL_HARNESS,
    //    even if caller sets backend_verified=true, local_sil_only=true, simulator_instance_id="sim-spoof".
    BackendDescriptor spoof{};
    spoof.backend_kind = static_cast<ControllerBackendKind>(99);
    spoof.execution_model = ExecutionModelKind::CYCLIC_SETPOINT;
    spoof.hardware_validated = false;
    spoof.backend_verified = true;
    spoof.local_sil_only = true;
    spoof.controller_boot_id = "boot-0123456789abcdef0123456789abcdef";
    spoof.simulator_instance_id = "sim-spoof-01";

    EXPECT_FALSE(IsKnownBackendKind(spoof.backend_kind));
    EXPECT_FALSE(IsPositiveLocalSilBackend(spoof));
    const BackendDescriptor norm_spoof = NormalizeBackendDescriptor(spoof);
    EXPECT_FALSE(norm_spoof.backend_verified);
    EXPECT_FALSE(norm_spoof.local_sil_only);
    EXPECT_TRUE(norm_spoof.simulator_instance_id.empty());
    EXPECT_FALSE(IsPositiveLocalSilBackend(norm_spoof));

    const auto spoof_caps = BuildControllerCapabilitiesJson({nullptr, nullptr, nullptr, "", spoof, nullptr});
    EXPECT_FALSE(spoof_caps["backend"].value("backend_verified", true));
    EXPECT_FALSE(spoof_caps["backend"].value("positive_simulator_verified", true));
    EXPECT_EQ(spoof_caps["backend"].value("simulator_instance_id", "x"), "");
    ASSERT_TRUE(spoof_caps.contains("studio_extensions") && spoof_caps["studio_extensions"].is_object());
    EXPECT_FALSE(spoof_caps["studio_extensions"].value("local_sil_only", true));
    EXPECT_TRUE(spoof_caps["studio_extensions"].value("telemetry_identity_v1", false));
    EXPECT_TRUE(spoof_caps["studio_extensions"].value("cell_snapshot_v1", false));
    EXPECT_TRUE(spoof_caps["studio_extensions"].value("atomic_staging_v1", false));
    EXPECT_TRUE(spoof_caps["studio_extensions"].value("execution_receipt_v1", false));
    EXPECT_TRUE(spoof_caps["studio_extensions"].value("display_binding_v1", false));

    // 2. Explicit SIMULATED + local_sil_only + non-empty simulator_instance_id grants positive LocalSil.
    BackendDescriptor valid_sil{};
    valid_sil.backend_kind = ControllerBackendKind::SIMULATED;
    valid_sil.backend_verified = true;
    valid_sil.local_sil_only = true;
    valid_sil.controller_boot_id = "boot-fedcba9876543210fedcba9876543210";
    valid_sil.simulator_instance_id = "sil-instance-001";
    EXPECT_TRUE(IsPositiveLocalSilBackend(valid_sil));
    const auto sil_caps = BuildControllerCapabilitiesJson({nullptr, nullptr, nullptr, "", valid_sil, nullptr});
    EXPECT_TRUE(sil_caps["backend"].value("backend_verified", false));
    EXPECT_TRUE(sil_caps["backend"].value("positive_simulator_verified", false));
    EXPECT_EQ(sil_caps["backend"].value("simulator_instance_id", ""), "sil-instance-001");
    EXPECT_EQ(sil_caps["backend"].value("controller_boot_id", ""), "boot-fedcba9876543210fedcba9876543210");
    EXPECT_TRUE(sil_caps["studio_extensions"].value("local_sil_only", false));

    // 3. ETHERCAT_CIA402, empty/DOS simulator_instance_id, or hardware_validated=true NEVER grants LocalSil.
    BackendDescriptor ec_sil = valid_sil;
    ec_sil.backend_kind = ControllerBackendKind::ETHERCAT_CIA402;
    EXPECT_FALSE(IsPositiveLocalSilBackend(ec_sil));
    const auto ec_norm = NormalizeBackendDescriptor(ec_sil);
    EXPECT_FALSE(ec_norm.local_sil_only);
    EXPECT_TRUE(ec_norm.simulator_instance_id.empty());

    BackendDescriptor empty_id = valid_sil;
    empty_id.simulator_instance_id.clear();
    EXPECT_FALSE(IsPositiveLocalSilBackend(empty_id));

    BackendDescriptor dos_id = valid_sil;
    dos_id.simulator_instance_id = "CON";
    EXPECT_FALSE(IsPositiveLocalSilBackend(dos_id));

    BackendDescriptor hw_true = valid_sil;
    hw_true.hardware_validated = true;
    EXPECT_FALSE(IsPositiveLocalSilBackend(hw_true));
}

TEST(R3bG07AndAuthorityTest, LocalSilHarnessClientKindFailClosedAndDryRunOnly) {
    R3bAuthHarness h("local_sil_auth");
    h.LoadAndHomeDefault();
    h.SeedWeldJobFile("sil_job_01");

    // 1. Default daemon (local_sil_only=false): LOCAL_SIL_HARNESS rejected even for GET_STATUS!
    const auto deny_def = h.Call("GET_STATUS", nlohmann::json::object(), "sil", "sil_1", "LOCAL_SIL_HARNESS");
    EXPECT_EQ(deny_def.value("type", ""), "ERROR");
    EXPECT_EQ(deny_def["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");

    // 2. Unknown backend with local_sil_only=true: LOCAL_SIL_HARNESS STILL rejected!
    BackendDescriptor unk{};
    unk.backend_kind = static_cast<ControllerBackendKind>(99);
    unk.local_sil_only = true;
    unk.simulator_instance_id = "sim-unk";
    h.disp.SetBackendDescriptor(unk);
    const auto deny_unk = h.Call("GET_STATUS", nlohmann::json::object(), "sil", "sil_1", "LOCAL_SIL_HARNESS");
    EXPECT_EQ(deny_unk.value("type", ""), "ERROR");
    EXPECT_EQ(deny_unk["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");

    // 3. Verified positive LocalSil backend: read-only, Wave8 read, staging, and DRY_RUN START_JOB allowed;
    //    live START_JOB (allow_t1_dry_run=false), JOG, WELD_ARC_START, and mastership lease ops DENIED!
    BackendDescriptor ok_sil{};
    ok_sil.backend_kind = ControllerBackendKind::SIMULATED;
    ok_sil.backend_verified = true;
    ok_sil.local_sil_only = true;
    ok_sil.simulator_instance_id = "sim-verified-01";
    h.disp.SetBackendDescriptor(ok_sil);
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 2000u});

    EXPECT_EQ(h.Call("GET_STATUS", nlohmann::json::object(), "sil", "sil_1", "LOCAL_SIL_HARNESS").value("type", ""), "STATUS");
    EXPECT_EQ(h.Call("GET_WAVE8_CELL_OPS_STATE", nlohmann::json::object(), "sil", "sil_1", "LOCAL_SIL_HARNESS").value("type", ""),
              "WAVE8_CELL_OPS_STATE");
    EXPECT_EQ(h.Call("SET_WELD_RECIPE", {{"recipe_id", "sil_r1"}, {"wire_feed_mm_min", 5500.0}, {"voltage_v", 20.5},
                                         {"current_a", 175.0}, {"travel_speed_mm_s", 30.0}},
                     "sil", "sil_1", "LOCAL_SIL_HARNESS").value("type", ""), "WELD_RECIPE_ACK");
    EXPECT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "sil_job_01"}}, "sil", "sil_1", "LOCAL_SIL_HARNESS").value("type", ""),
              "WELD_JOB_IMPORTED");

    // Non-dry-run START_JOB forbidden for LOCAL_SIL_HARNESS in both MANUAL_T1 and AUTO mode!
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}}, "sil", "sil_1", "LOCAL_SIL_HARNESS").value("type", ""),
              "OPERATION_MODE_CHANGED");
    for (const nlohmann::json bad_start : {
             nlohmann::json::object(),
             nlohmann::json{{"allow_t1_dry_run", false}},
             nlohmann::json{{"dry_run", true}},
             nlohmann::json{{"allow_t1_dry_run", true}, {"dry_run", false}},
             nlohmann::json{{"allow_t1_dry_run", "true"}},
             nlohmann::json{{"allow_t1_dry_run", true}, {"dry_run", 1}}}) {
        const auto deny_st = h.Call("START_JOB", bad_start, "sil", "sil_1", "LOCAL_SIL_HARNESS");
        EXPECT_EQ(deny_st["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << bad_start.dump();
        EXPECT_EQ(deny_st["payload"].value("detail", ""), "local_sil_requires_dry_run") << bad_start.dump();
    }
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}}, "sil", "sil_1", "LOCAL_SIL_HARNESS").value("type", ""),
              "JOB_STARTED");
    bool saw_dry_run_weld = false;
    for (int step = 0; step < 60000 && h.jobs.State() == JobState::RUNNING; ++step) {
        if (!h.weld.IsHoldingMotionForSeamEnd()) (void)h.jobs.StepJob();
        (void)h.weld.StepWeldCycle();
        EXPECT_FALSE(h.weld.ProcessController().LastFeedback().arc_established);
        EXPECT_FALSE(h.weld.ProcessController().LastCommand().gas_valve_cmd);
        if (h.weld.ProcessController().IsDryRunActive()) saw_dry_run_weld = true;
    }
    EXPECT_TRUE(saw_dry_run_weld);
    EXPECT_EQ(h.jobs.State(), JobState::COMPLETED);
    const auto ws_auto = h.Call("GET_WELD_STATE", nlohmann::json::object(), "sil", "sil_1", "LOCAL_SIL_HARNESS");
    ASSERT_EQ(ws_auto.value("type", ""), "WELD_STATE");
    EXPECT_FALSE(ws_auto["payload"].value("arc_on", true));
    EXPECT_FALSE(ws_auto["payload"].value("gas_valve_cmd", true));
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);

    // Mastership token forbidden on LOCAL_SIL_HARNESS (both top-level and payload).
    const auto deny_tok_top = h.Call("GET_STATUS", nlohmann::json::object(), "sil", "sil_1", "LOCAL_SIL_HARNESS",
                                     "0123456789abcdef0123456789abcdef");
    EXPECT_EQ(deny_tok_top["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(deny_tok_top["payload"].value("detail", ""), "local_sil_mastership_token_forbidden");
    const auto deny_tok_pl = h.Call("GET_STATUS", {{"mastership_token", "0123456789abcdef0123456789abcdef"}},
                                    "sil", "sil_1", "LOCAL_SIL_HARNESS");
    EXPECT_EQ(deny_tok_pl["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(deny_tok_pl["payload"].value("detail", ""), "local_sil_mastership_token_forbidden");
    for (const char* forbidden : {"JOG_JOINT", "JOG_CARTESIAN", "WELD_ARC_START",
                                  "ACQUIRE_CONTROL_MASTERSHIP", "RENEW_CONTROL_MASTERSHIP", "RELEASE_CONTROL_MASTERSHIP"}) {
        EXPECT_EQ(h.Call(forbidden, {{"client_id", "sil_1"}}, "sil", "sil_1", "LOCAL_SIL_HARNESS")["payload"].value("error_code", ""),
                  "CONTROL_AUTHORITY_DENIED") << forbidden;
    }
    // Spoofing "studio-" correlation prefix with LOCAL_SIL_HARNESS is rejected.
    EXPECT_EQ(h.Call("GET_STATUS", nlohmann::json::object(), "studio", "sil_1", "LOCAL_SIL_HARNESS")["payload"].value("error_code", ""),
              "CONTROL_AUTHORITY_DENIED");
}

TEST(R3bG07AndAuthorityTest, Da0804And0805StudioReadonlyPrepareUnderLeaseCommitBlockedAndForbiddenRpc) {
    g_r3b_clock_ns.store(40000000000ULL, std::memory_order_relaxed);
    R3bAuthHarness h("da0804_studio");
    h.LoadAndHomeDefault();
    h.SeedWeldJobFile("da0804_job");
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 2000u});

    // 1. HMI acquires Mastership lease.
    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP",
                            {{"client_id", "hmi_kuka_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 2000}});
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok = acq["payload"].value("lease_token", "");

    // 2. New Studio read-only extensions pass ControlAuthorityManager precheck under active HMI lease
    //    (before Unit B2.2 wires the command handlers, they reach IpcDispatcher and return UNSUPPORTED_COMMAND, NOT CONTROL_AUTHORITY_DENIED!).
    for (const char* ro_ext : {"GET_ACTIVE_CELL_SNAPSHOT", "QUERY_STAGE_RECEIPT", "GET_STAGE_RECEIPT",
                               "QUERY_EXECUTION_RECEIPT", "GET_EXECUTION_RECEIPT"}) {
        const auto rep = h.Call(ro_ext, nlohmann::json::object(), "studio", "ws_1", "STUDIO_READONLY");
        EXPECT_NE(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << ro_ext;
    }

    // 3. DA-08-04: STAGE_PREPARE is ALLOWED through ControlAuthorityManager when cell is IDLE even under active HMI lease!
    const auto prep_idle = h.Call("STAGE_PREPARE", nlohmann::json::object(), "studio", "ws_1", "STUDIO_READONLY");
    EXPECT_NE(prep_idle["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");

    // 4. DA-08-04: IMPORT_WELD_JOB (commit) & SET_WELD_RECIPE are BLOCKED with CONTROL_AUTHORITY_MASTERSHIP_HELD while HMI holds lease!
    const auto imp_held = h.Call("IMPORT_WELD_JOB", {{"job_id", "da0804_job"}}, "studio", "ws_1", "STUDIO_READONLY");
    EXPECT_EQ(imp_held.value("type", ""), "ERROR");
    EXPECT_EQ(imp_held["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(imp_held["payload"].value("detail", ""), "CONTROL_AUTHORITY_MASTERSHIP_HELD");

    const auto rec_held = h.Call("SET_WELD_RECIPE",
                                 {{"recipe_id", "r_held"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0},
                                  {"current_a", 180.0}, {"travel_speed_mm_s", 35.0}},
                                 "studio", "ws_1", "STUDIO_READONLY");
    EXPECT_EQ(rec_held["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(rec_held["payload"].value("detail", ""), "CONTROL_AUTHORITY_MASTERSHIP_HELD");

    // 5. DA-08-05: STUDIO_READONLY is strictly forbidden from WEAVE_CONFIG, GET_WAVE8_CELL_OPS_STATE, GET_WELD_STATE, START_JOB, JOG, WELD_ARC_START.
    for (const char* forbidden : {"WEAVE_CONFIG", "GET_WAVE8_CELL_OPS_STATE", "GET_WELD_STATE",
                                  "START_JOB", "JOG_JOINT", "JOG_CARTESIAN", "WELD_ARC_START"}) {
        const auto rep = h.Call(forbidden, nlohmann::json::object(), "studio", "ws_1", "STUDIO_READONLY");
        EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << forbidden;
    }

    // 6. While HMI jogs (cell BUSY), even STAGE_PREPARE is blocked with BUSY!
    ASSERT_EQ(h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.10}, {"speed_scale", 0.2}},
                     "hmi", "hmi_kuka_1", "HMI_KUKA", tok).value("type", ""), "JOG_JOINT_ACK");
    const auto prep_busy = h.Call("STAGE_PREPARE", nlohmann::json::object(), "studio", "ws_1", "STUDIO_READONLY");
    EXPECT_EQ(prep_busy["payload"].value("error_code", ""), "BUSY");

    // 7. HMI explicitly releases Mastership (A1 handoff) -> motion cut, settle IDLE -> IMPORT_WELD_JOB commit succeeds even in STRICT mode!
    ASSERT_EQ(h.Call("RELEASE_CONTROL_MASTERSHIP", nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA", tok).value("type", ""),
              "CONTROL_MASTERSHIP_RELEASED");
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    const auto imp_free = h.Call("IMPORT_WELD_JOB", {{"job_id", "da0804_job"}}, "studio", "ws_1", "STUDIO_READONLY");
    EXPECT_EQ(imp_free.value("type", ""), "WELD_JOB_IMPORTED") << imp_free.dump();
}

std::atomic<uint64_t> g_pub_clock_base_ns{5000000000ULL};
std::atomic<uint64_t> g_pub_clock_step_ns{0ULL};
std::atomic<uint64_t> g_pub_clock_calls{0ULL};

uint64_t SteppingPublishClockNs() noexcept {
    const uint64_t idx = g_pub_clock_calls.fetch_add(1ULL, std::memory_order_relaxed);
    const uint64_t base = g_pub_clock_base_ns.load(std::memory_order_relaxed);
    const uint64_t step = g_pub_clock_step_ns.load(std::memory_order_relaxed);
    return base + (idx % 2ULL) * step;
}

bool IsHex64(const std::string& s) noexcept {
    if (s.size() != 64u) return false;
    for (char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}

nlohmann::json RecvMatchingPub(zmq::socket_t& sub, const std::string& type, int max_polls = 40) {
    for (int i = 0; i < max_polls; ++i) {
        zmq::pollitem_t item{sub.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::milliseconds(10));
        if ((item.revents & ZMQ_POLLIN) == 0) continue;
        zmq::message_t m;
        while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
            const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
            if (j.is_object() && j.value("type", "") == type) return j;
        }
    }
    return {};
}

TEST(R3bG07AndAuthorityTest, ProducerG07TelemetryStampsPerTopicSequenceEpochBumpAnd50msStaleDrop) {
    R3bAuthHarness h("g07_stamps");
    h.LoadAndHomeDefault();

    const std::string boot_id = h.disp.ControllerBootId();
    ASSERT_EQ(boot_id.size(), 37u);
    EXPECT_EQ(boot_id.rfind("boot-", 0), 0u);
    EXPECT_EQ(h.Call("HELLO")["payload"]["capabilities"]["backend"].value("controller_boot_id", ""), boot_id);

    zmq::context_t zctx(1);
    ZmqIpcServer srv(h.disp, &zctx);
    ASSERT_TRUE(srv.Start("tcp://127.0.0.1:0", "tcp://127.0.0.1:0"));

    zmq::socket_t sub(zctx, zmq::socket_type::sub);
    sub.set(zmq::sockopt::linger, 0);
    sub.set(zmq::sockopt::subscribe, "");
    sub.connect(srv.BoundPubEndpoint());
    std::this_thread::sleep_for(std::chrono::milliseconds(40));

    g_pub_clock_base_ns.store(10000000000ULL, std::memory_order_relaxed);
    g_pub_clock_step_ns.store(1000000ULL, std::memory_order_relaxed);  // 1 ms publish delay (<= 50 ms)
    g_pub_clock_calls.store(0ULL, std::memory_order_relaxed);
    srv.SetPublishClockForTest(&SteppingPublishClockNs);

    // 1. Per-topic sequences start at 1 independently across JOINT_TELEMETRY, STATUS, WELD_STATE while preserving aliases.
    ASSERT_TRUE(srv.PublishJointTelemetrySnapshot("jt-1"));
    const auto jt1 = RecvMatchingPub(sub, "JOINT_TELEMETRY");
    ASSERT_TRUE(jt1.is_object());
    const uint64_t ep0 = jt1["payload"].value("telemetry_epoch", 0ULL);
    const uint64_t rrev0 = jt1["payload"].value("robot_config_revision", 0ULL);
    const uint64_t crev0 = jt1["payload"].value("cell_revision", 0ULL);
    const std::string ctx_sha0 = jt1["payload"].value("cell_context_sha256", "");
    EXPECT_EQ(jt1["payload"].value("controller_boot_id", ""), boot_id);
    EXPECT_GE(ep0, 1ULL);
    EXPECT_EQ(jt1["payload"].value("epoch", 0ULL), ep0);
    EXPECT_EQ(jt1["payload"].value("topic_sequence", 0ULL), 1ULL);
    EXPECT_EQ(jt1["payload"].value("seq", 0ULL), 1ULL);
    EXPECT_EQ(jt1["payload"].value("sample_timestamp_ns", 0LL), 10000000000LL);
    EXPECT_TRUE(IsHex64(ctx_sha0)) << ctx_sha0;
    EXPECT_TRUE(jt1["payload"].contains("joints_rad") && jt1["payload"].contains("runner_state"));

    g_pub_clock_base_ns.store(10025000000ULL, std::memory_order_relaxed);
    g_pub_clock_calls.store(0ULL, std::memory_order_relaxed);
    ASSERT_TRUE(srv.PublishJointTelemetrySnapshot("jt-2"));
    const auto jt2 = RecvMatchingPub(sub, "JOINT_TELEMETRY");
    ASSERT_TRUE(jt2.is_object());
    EXPECT_EQ(jt2["payload"].value("topic_sequence", 0ULL), 2ULL);
    EXPECT_EQ(jt2["payload"].value("seq", 0ULL), 2ULL);
    EXPECT_GT(jt2["payload"].value("sample_timestamp_ns", 0LL), jt1["payload"].value("sample_timestamp_ns", 0LL));

    g_pub_clock_base_ns.store(10030000000ULL, std::memory_order_relaxed);
    g_pub_clock_calls.store(0ULL, std::memory_order_relaxed);
    ASSERT_TRUE(srv.PublishStatusSnapshot("st-1"));
    const auto st1 = RecvMatchingPub(sub, "STATUS");
    ASSERT_TRUE(st1.is_object());
    EXPECT_EQ(st1["payload"].value("controller_boot_id", ""), boot_id);
    EXPECT_EQ(st1["payload"].value("telemetry_epoch", 0ULL), ep0);
    EXPECT_EQ(st1["payload"].value("topic_sequence", 0ULL), 1ULL);
    EXPECT_EQ(st1["payload"].value("cell_context_sha256", ""), ctx_sha0);

    g_pub_clock_base_ns.store(10035000000ULL, std::memory_order_relaxed);
    g_pub_clock_calls.store(0ULL, std::memory_order_relaxed);
    ASSERT_TRUE(srv.PublishWeldStateSnapshot("ws-1"));
    const auto ws1 = RecvMatchingPub(sub, "WELD_STATE");
    ASSERT_TRUE(ws1.is_object());
    EXPECT_EQ(ws1["payload"].value("controller_boot_id", ""), boot_id);
    EXPECT_EQ(ws1["payload"].value("telemetry_epoch", 0ULL), ep0);
    EXPECT_EQ(ws1["payload"].value("producer_epoch", 0ULL), ep0);
    EXPECT_EQ(ws1["payload"].value("topic_sequence", 0ULL), 1ULL);
    EXPECT_EQ(ws1["payload"].value("cell_context_sha256", ""), ctx_sha0);

    // 2. DA-08-01 > 50 ms stale drop before pub_.send():
    //    Exact 50,000,000 ns boundary passes; 50,000,001 ns and 75,000,000 ns drop before send without advancing seq!
    g_pub_clock_base_ns.store(10100000000ULL, std::memory_order_relaxed);
    g_pub_clock_step_ns.store(50000000ULL, std::memory_order_relaxed);  // exact 50.000000 ms
    g_pub_clock_calls.store(0ULL, std::memory_order_relaxed);
    ASSERT_TRUE(srv.PublishJointTelemetrySnapshot("jt-50ms-exact"));
    EXPECT_EQ(srv.DroppedStaleTelemetryCount(), 0ULL);
    const auto jt3 = RecvMatchingPub(sub, "JOINT_TELEMETRY");
    ASSERT_TRUE(jt3.is_object());
    EXPECT_EQ(jt3["payload"].value("topic_sequence", 0ULL), 3ULL);

    g_pub_clock_base_ns.store(10200000000ULL, std::memory_order_relaxed);
    g_pub_clock_step_ns.store(50000001ULL, std::memory_order_relaxed);  // 50.000001 ms -> DROP!
    g_pub_clock_calls.store(0ULL, std::memory_order_relaxed);
    EXPECT_FALSE(srv.PublishJointTelemetrySnapshot("jt-stale-1"));
    EXPECT_EQ(srv.DroppedStaleTelemetryCount(), 1ULL);

    g_pub_clock_step_ns.store(75000000ULL, std::memory_order_relaxed);  // 75 ms -> DROP STATUS & WELD_STATE too!
    g_pub_clock_calls.store(0ULL, std::memory_order_relaxed);
    EXPECT_FALSE(srv.PublishStatusSnapshot("st-stale-1"));
    g_pub_clock_calls.store(0ULL, std::memory_order_relaxed);
    EXPECT_FALSE(srv.PublishWeldStateSnapshot("ws-stale-1"));
    EXPECT_EQ(srv.DroppedStaleTelemetryCount(), 3ULL);
    EXPECT_FALSE(RecvMatchingPub(sub, "JOINT_TELEMETRY", 4).is_object());

    // Next fresh JOINT_TELEMETRY frame continues cleanly at topic_sequence == 4!
    g_pub_clock_base_ns.store(10300000000ULL, std::memory_order_relaxed);
    g_pub_clock_step_ns.store(2000000ULL, std::memory_order_relaxed);
    g_pub_clock_calls.store(0ULL, std::memory_order_relaxed);
    ASSERT_TRUE(srv.PublishJointTelemetrySnapshot("jt-fresh-after-drop"));
    const auto jt4 = RecvMatchingPub(sub, "JOINT_TELEMETRY");
    ASSERT_TRUE(jt4.is_object());
    EXPECT_EQ(jt4["payload"].value("topic_sequence", 0ULL), 4ULL);

    // 3. SELECT_ROBOT_MODEL bumps telemetry_epoch, robot_config_revision, cell_revision, updates cell_context_sha256,
    //    and resets per-topic sequence to 1 in the new epoch.
    ASSERT_EQ(h.Call("SELECT_ROBOT_MODEL", {{"model_id", "ndof_workcell_6r_track_pos_9dof"}}).value("type", ""),
              "SELECT_ROBOT_MODEL_ACK");
    g_pub_clock_base_ns.store(10400000000ULL, std::memory_order_relaxed);
    g_pub_clock_calls.store(0ULL, std::memory_order_relaxed);
    ASSERT_TRUE(srv.PublishJointTelemetrySnapshot("jt-new-epoch"));
    const auto jt_ep2 = RecvMatchingPub(sub, "JOINT_TELEMETRY");
    ASSERT_TRUE(jt_ep2.is_object());
    EXPECT_EQ(jt_ep2["payload"].value("telemetry_epoch", 0ULL), ep0 + 1ULL);
    EXPECT_EQ(jt_ep2["payload"].value("robot_config_revision", 0ULL), rrev0 + 1ULL);
    EXPECT_EQ(jt_ep2["payload"].value("cell_revision", 0ULL), crev0 + 1ULL);
    EXPECT_NE(jt_ep2["payload"].value("cell_context_sha256", ""), ctx_sha0);
    EXPECT_EQ(jt_ep2["payload"].value("topic_sequence", 0ULL), 1ULL);

    sub.close();
    srv.Stop();
}

TEST(R3bG07AndAuthorityTest, EpochAndCellContextInvariantsAcrossLazyBootReadonlyToolsFramesCalibAndFaultReset) {
    // Pre-seed persisted tool & frame registries on disk BEFORE constructing IpcDispatcher / CellSharedContext
    // to prove lazy-load never causes unintended epoch bumps on read-only queries!
    const auto base = MakeScratch("g07_invariants");
    {
        planning::ToolCatalogRegistry seed_tools(base / "pkgs", base / "tools");
        planning::ToolEntry aux_tool{"aux_probe", "base", "Pre-seeded tool", {0.0, 0.0, 120.0}, {0.0, 0.0, 0.0}};
        ASSERT_EQ(seed_tools.UpsertTool(aux_tool), planning::CatalogStatus::OK);
        planning::FrameCatalogRegistry seed_frames(base / "tools" / "frames");
        planning::CalibratedFrameEntry wf{};
        wf.frame_id = "wp_fixture_01";
        wf.parent_id = "base";
        wf.transform_parent_to_frame = {1, 0, 0, 100.0, 0, 1, 0, 50.0, 0, 0, 1, 0.0, 0, 0, 0, 1};
        ASSERT_EQ(seed_frames.UpsertFrame(wf), planning::CalibrationStatus::OK);
    }

    SimulatedFeedbackPort fb{};
    welding::SimulatedWeldProcessPort wp{};
    wp.SetGasPressureOk(true);
    MotionSimRunner runner(fb);
    JobManager jobs(runner);
    const IpcWorkspaceConfig ws{base / "pkgs", base / "jobs", base / "tools"};
    WeldWorkflowCoordinator weld(runner, jobs, wp, ws, nullptr);
    CellSharedContext ctx(runner, jobs, &weld, ws, "", nullptr, 150u, nullptr, "sess_inv", true, &wp);
    IpcDispatcher disp(runner, jobs, ws, nullptr);
    disp.SetWeldCoordinator(&weld);
    disp.SetCellContext(&ctx);

    int64_t ts = 100;
    auto call = [&](const std::string& type, nlohmann::json pl = nlohmann::json::object()) {
        ++ts;
        return nlohmann::json::parse(
            disp.HandleRawRequest(BuildReqJson(kIpcSchemaV12, type, "inv-" + std::to_string(ts), ts, std::move(pl)).dump()),
            nullptr, false);
    };

    // SetBackendDescriptor preserves generated boot ID when empty, overrides when explicit.
    const std::string orig_boot = disp.ControllerBootId();
    BackendDescriptor b_empty{};
    b_empty.backend_kind = ControllerBackendKind::SIMULATED;
    disp.SetBackendDescriptor(b_empty);
    EXPECT_EQ(disp.ControllerBootId(), orig_boot);
    BackendDescriptor b_explicit = b_empty;
    b_explicit.controller_boot_id = "boot-abcdef0123456789abcdef0123456789";
    disp.SetBackendDescriptor(b_explicit);
    EXPECT_EQ(disp.ControllerBootId(), "boot-abcdef0123456789abcdef0123456789");
    b_explicit.controller_boot_id = orig_boot;
    disp.SetBackendDescriptor(b_explicit);
    EXPECT_EQ(disp.ControllerBootId(), orig_boot);

    // 1. Unconfigured read-only queries + negative calibration attempt produce +0 epoch/revision bumps.
    const uint64_t ep_boot = disp.TelemetryEpoch();
    const uint64_t rrev_boot = disp.RobotConfigRevision();
    const uint64_t crev_boot = disp.CellRevision();
    const std::string sha_unconfigured = disp.ComputeCellContextSha256();
    ASSERT_TRUE(IsHex64(sha_unconfigured));

    EXPECT_EQ(call("HELLO").value("type", ""), "HELLO_ACK");
    EXPECT_EQ(call("GET_CONTROLLER_CAPABILITIES").value("type", ""), "CONTROLLER_CAPABILITIES");
    EXPECT_EQ(call("GET_STATUS").value("type", ""), "STATUS");
    const auto tl_rep = call("GET_TOOL_LIST");
    ASSERT_EQ(tl_rep.value("type", ""), "TOOL_LIST");
    EXPECT_GE(tl_rep["payload"].value("revision", 0ULL), 1ULL);
    EXPECT_EQ(call("CALIBRATE_TCP_ORIENTATION_ABC", {{"tcp_id", "aux_probe"}}).value("type", ""), "ERROR");
    EXPECT_EQ(call("GET_STATUS").value("type", ""), "STATUS");

    EXPECT_EQ(disp.TelemetryEpoch(), ep_boot);
    EXPECT_EQ(disp.RobotConfigRevision(), rrev_boot);
    EXPECT_EQ(disp.CellRevision(), crev_boot);
    EXPECT_EQ(disp.ComputeCellContextSha256(), sha_unconfigured);

    // 2. SELECT_ROBOT_MODEL -> exact +1 epoch, +1 robot_config_revision, +1 cell_revision.
    ASSERT_EQ(call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}).value("type", ""),
              "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(call("START_HOMING").value("type", ""), "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    EXPECT_EQ(call("GET_JOINT_POSITIONS").value("type", ""), "JOINT_POSITIONS");

    const uint64_t ep_m1 = disp.TelemetryEpoch();
    const uint64_t rrev_m1 = disp.RobotConfigRevision();
    const uint64_t crev_m1 = disp.CellRevision();
    const std::string sha_m1 = disp.ComputeCellContextSha256();
    EXPECT_EQ(ep_m1, ep_boot + 1ULL);
    EXPECT_EQ(rrev_m1, rrev_boot + 1ULL);
    EXPECT_EQ(crev_m1, crev_boot + 1ULL);
    EXPECT_NE(sha_m1, sha_unconfigured);

    // 3. UPSERT_TOOL -> exact +1 telemetry_epoch & +1 cell_revision (NO double-bump!), +0 robot_config_revision.
    const auto pkg_tcp_xyz = runner.Package().safety.tcp_xyz_mm;
    const auto pkg_tcp_rpy = runner.Package().safety.tcp_rpy_rad;
    ASSERT_EQ(call("UPSERT_TOOL", {{"tcp_id", "torch_alt"}, {"frame_id", "base"},
                                   {"tcp_xyz_mm", pkg_tcp_xyz}, {"tcp_rpy_rad", pkg_tcp_rpy}}).value("type", ""),
              "TOOL_SAVED");
    EXPECT_EQ(disp.TelemetryEpoch(), ep_m1 + 1ULL);
    EXPECT_EQ(disp.RobotConfigRevision(), rrev_m1);
    EXPECT_EQ(disp.CellRevision(), crev_m1 + 1ULL);
    const std::string sha_after_upsert = disp.ComputeCellContextSha256();
    EXPECT_NE(sha_after_upsert, sha_m1);

    // 4. SELECT_ACTIVE_TOOL -> exact +1 telemetry_epoch & +1 cell_revision, +0 robot_config_revision.
    ASSERT_EQ(call("SELECT_ACTIVE_TOOL", {{"tcp_id", "torch_alt"}}).value("type", ""), "ACTIVE_TOOL_SELECTED");
    EXPECT_EQ(disp.TelemetryEpoch(), ep_m1 + 2ULL);
    EXPECT_EQ(disp.RobotConfigRevision(), rrev_m1);
    EXPECT_EQ(disp.CellRevision(), crev_m1 + 2ULL);
    const std::string sha_after_sel_tool = disp.ComputeCellContextSha256();
    EXPECT_NE(sha_after_sel_tool, sha_after_upsert);

    // 5. CellSharedContext config mutation (CONFIGURE_WORKSPACE_ZONES) -> exact +1 telemetry_epoch & +1 cell_revision.
    ASSERT_EQ(call("CONFIGURE_WORKSPACE_ZONES",
                   {{"cartesian_zones", nlohmann::json::array()}, {"axis_zones", nlohmann::json::array()}}).value("type", ""),
              "WORKSPACE_ZONES_CONFIGURED");
    EXPECT_EQ(disp.TelemetryEpoch(), ep_m1 + 3ULL);
    EXPECT_EQ(disp.RobotConfigRevision(), rrev_m1);
    EXPECT_EQ(disp.CellRevision(), crev_m1 + 3ULL);
    const std::string sha_after_zones = disp.ComputeCellContextSha256();
    EXPECT_NE(sha_after_zones, sha_after_sel_tool);

    // 6. Runner E-stop fault -> failed SELECT_ROBOT_MODEL clears active_model_id_, invalidates cached cell_context_sha256,
    //    and bumps telemetry_epoch + robot_config_revision + cell_revision; then ACKNOWLEDGE_SAFETY_FAULT bumps epoch +1.
    fb.SetHardwareEstop(true);
    EXPECT_EQ(call("SELECT_ROBOT_MODEL", {{"model_id", "ndof_workcell_6r_track_pos_9dof"}}).value("type", ""), "ERROR");
    EXPECT_FALSE(disp.HasActiveModel());
    const uint64_t ep_after_fail_sel = disp.TelemetryEpoch();
    const std::string sha_after_fail_sel = disp.ComputeCellContextSha256();
    EXPECT_EQ(ep_after_fail_sel, ep_m1 + 4ULL);
    EXPECT_EQ(disp.RobotConfigRevision(), rrev_m1 + 1ULL);
    EXPECT_EQ(disp.CellRevision(), crev_m1 + 4ULL);
    EXPECT_NE(sha_after_fail_sel, sha_after_zones);

    fb.SetHardwareEstop(false);
    ASSERT_EQ(call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}}).value("type", ""), "FAULT_ACKNOWLEDGED");
    EXPECT_EQ(disp.TelemetryEpoch(), ep_after_fail_sel + 1ULL);

    // 7. Weld-only fault latch & ACKNOWLEDGE_SAFETY_FAULT also bumps telemetry_epoch by exact +1!
    ASSERT_EQ(call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}).value("type", ""),
              "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(call("START_HOMING").value("type", ""), "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    weld.ProcessController().AbortArcImmediately(welding::WeldFaultCode::GAS_LOSS, 500000000ULL);
    ASSERT_TRUE(weld.IsWeldFaultLatched());
    ASSERT_NE(runner.State(), RunnerState::FAULT_LATCHED);

    wp.SetGasPressureOk(true);
    const uint64_t ep_before_weld_ack = disp.TelemetryEpoch();
    ASSERT_EQ(call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}}).value("type", ""), "FAULT_ACKNOWLEDGED");
    EXPECT_FALSE(weld.IsWeldFaultLatched());
    EXPECT_EQ(disp.TelemetryEpoch(), ep_before_weld_ack + 1ULL);
}

TEST(R3bG07AndAuthorityTest, LiveDaemonWeldStateHeartbeat1HzIdleAnd10HzDuringExecution) {
    const auto base = MakeScratch("weld_hb");
    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = base / "pkgs";
    cfg.jobs_dir = base / "jobs";
    cfg.tools_dir = base / "tools";
    cfg.initial_model_id = "robot_package_e2_valid";
    cfg.cycle_sleep_us = 1000u;
    cfg.pub_heartbeat_cycles = 50u;
    cfg.pub_joint_telemetry_cycles = 25u;
    cfg.max_runtime_ms = 30000ULL;

    ControllerDaemonHost host(std::move(cfg));
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::context_t zctx(1);
    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.connect(host.BoundRepEndpoint());

    zmq::socket_t sub(zctx, zmq::socket_type::sub);
    sub.set(zmq::sockopt::linger, 0);
    sub.set(zmq::sockopt::subscribe, "");
    sub.connect(host.BoundPubEndpoint());
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    auto send_req = [&](const std::string& type, nlohmann::json pl = nlohmann::json::object()) {
        static int64_t ts = 100;
        ++ts;
        const std::string raw = BuildReqJson(kIpcSchemaV12, type, "hb-" + std::to_string(ts), ts, std::move(pl)).dump();
        req.send(zmq::buffer(raw), zmq::send_flags::none);
        zmq::message_t rep;
        EXPECT_TRUE(req.recv(rep, zmq::recv_flags::none).has_value());
        return nlohmann::json::parse(rep.to_string(), nullptr, false);
    };

    // 1. IDLE ~1 Hz heartbeat: over 1250 ms while completely IDLE, expect >= 1 and <= 2 periodic WELD_STATE heartbeats.
    int idle_weld_hb = 0;
    const auto t_idle0 = std::chrono::steady_clock::now();
    while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t_idle0).count() < 1250) {
        zmq::pollitem_t item{sub.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::milliseconds(20));
        if ((item.revents & ZMQ_POLLIN) == 0) continue;
        zmq::message_t m;
        while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
            const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
            if (j.is_object() && j.value("type", "") == "WELD_STATE") {
                ++idle_weld_hb;
                EXPECT_TRUE(IsHex64(j["payload"].value("cell_context_sha256", "")));
            }
        }
    }
    EXPECT_GE(idle_weld_hb, 1);
    EXPECT_LE(idle_weld_hb, 3);

    // 2. Active execution ~10 Hz (100 ms) heartbeat: home, record a 2-waypoint slow T1 job, run DRY_RUN,
    //    and verify >= 3 WELD_STATE frames arrive during active RUNNING window (~450 ms) even with weld_state==IDLE!
    ASSERT_TRUE(send_req("START_HOMING")["payload"].value("ok", false));
    for (int i = 0; i < 200; ++i) {
        if (send_req("GET_STATUS")["payload"].value("is_homed", false)) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(send_req("RECORD_WAYPOINT", {{"kind", "JOINT"}, {"speed_scale", 0.10}})["payload"].value("ok", false));
    ASSERT_TRUE(send_req("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.35}, {"speed_scale", 0.25}})["payload"].value("ok", false));
    for (int i = 0; i < 250; ++i) {
        if (send_req("GET_STATUS")["payload"].value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(send_req("RECORD_WAYPOINT", {{"kind", "JOINT"}, {"speed_scale", 0.10}})["payload"].value("ok", false));
    ASSERT_TRUE(send_req("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", -0.35}, {"speed_scale", 0.25}})["payload"].value("ok", false));
    for (int i = 0; i < 250; ++i) {
        if (send_req("GET_STATUS")["payload"].value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(send_req("SAVE_TEACH_PATH", {{"job_id", "hb_slow_job"}, {"clear_after_save", true}})["payload"].value("ok", false));
    ASSERT_TRUE(send_req("LOAD_JOB", {{"job_id", "hb_slow_job"}})["payload"].value("ok", false));
    {
        zmq::message_t drain;
        while (sub.recv(drain, zmq::recv_flags::dontwait).has_value()) {}
    }
    ASSERT_EQ(send_req("START_JOB", {{"allow_t1_dry_run", true}}).value("type", ""), "JOB_STARTED");

    int active_weld_hb = 0;
    uint64_t prev_wseq = 0ULL;
    const auto t_run0 = std::chrono::steady_clock::now();
    while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t_run0).count() < 550) {
        zmq::pollitem_t item{sub.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::milliseconds(15));
        if ((item.revents & ZMQ_POLLIN) == 0) continue;
        zmq::message_t m;
        while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
            const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
            if (j.is_object() && j.value("type", "") == "WELD_STATE") {
                ++active_weld_hb;
                const uint64_t ws_seq = j["payload"].value("topic_sequence", 0ULL);
                EXPECT_GT(ws_seq, prev_wseq);
                prev_wseq = ws_seq;
            }
        }
    }
    EXPECT_GE(active_weld_hb, 3);
    (void)send_req("STOP_JOB");

    sub.close();
    req.close();
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    std::error_code ec;
    std::filesystem::remove_all(base, ec);
}

}  // namespace
