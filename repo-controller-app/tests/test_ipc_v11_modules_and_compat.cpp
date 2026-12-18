#include <gtest/gtest.h>
#include "robotcontroller/ipc/BurstProgramAndIoIpcModule.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace robotcontroller;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
std::atomic<uint64_t> g_u5_id{1ULL};

std::filesystem::path MakeScratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("b21u5_" + std::string(tag) + "_" + std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_u5_id.fetch_add(1ULL)));
    for (const char* sub : {"jobs", "tools", "data", "pins"}) std::filesystem::create_directories(d / sub);
    return d;
}

std::string MakeEnv(const char* ver, const std::string& type, int64_t& ts, nlohmann::json pl = nlohmann::json::object()) {
    ++ts;
    return nlohmann::json{{"schema_version", ver}, {"type", type}, {"correlation_id", "c-" + std::to_string(ts)}, {"ts_ms", ts}, {"payload", std::move(pl)}}.dump();
}

nlohmann::json SendZmq(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    const auto ok = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(ok.has_value());
    return ok.has_value() ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json{};
}

struct InMemHarness {
    std::filesystem::path base;
    jobs::SimulatedFeedbackPort fb{};
    welding::SimulatedWeldProcessPort wp{};
    jobs::MotionSimRunner runner{fb};
    jobs::JobManager jobs{runner};
    ipc::IpcWorkspaceConfig ws;
    ipc::WeldWorkflowCoordinator weld;
    ipc::CellSharedContext ctx;
    ipc::IpcDispatcher disp;
    int64_t ts = 1;

    explicit InMemHarness(const char* tag)
        : base(MakeScratch(tag)),
          ws{ROBOTCONTROLLER_FIXTURE_DIR, base / "jobs", base / "tools"},
          weld(runner, jobs, wp, ws, nullptr),
          ctx(runner, jobs, &weld, ws, "", nullptr, 150u, nullptr, "", true, &wp),
          disp(runner, jobs, ws, nullptr) {
        wp.SetGasPressureOk(true);
        wp.SetIgnitionDelayNs(2000000ULL);
        disp.SetWeldCoordinator(&weld);
        disp.SetCellContext(&ctx);
    }
    nlohmann::json Call11(const std::string& t, nlohmann::json pl = nlohmann::json::object()) {
        return nlohmann::json::parse(disp.HandleRawRequest(MakeEnv("ipc/1.1", t, ts, std::move(pl))), nullptr, false);
    }
    nlohmann::json Call10(const std::string& t, nlohmann::json pl = nlohmann::json::object()) {
        return nlohmann::json::parse(disp.HandleRawRequest(MakeEnv("ipc/1.0", t, ts, std::move(pl))), nullptr, false);
    }
};

TEST(IpcV11ModulesAndCompatR3, UnitAll31CommandsCasForeignKeyTombstoneAndSafeIo) {
    InMemHarness h("unit31");

    // 1. Schema negotiation & safety override trap across ipc/1.0, ipc/1.1, and ipc/1.2 (updated in KABOT-IPC-CAPS-U2 D2-A)
    const auto h10 = h.Call10("HELLO");
    EXPECT_EQ(h10["schema_version"], "ipc/1.0");
    EXPECT_EQ(h10["payload"]["negotiated_version"], "ipc/1.0");
    EXPECT_EQ(h10["payload"]["server_max_version"], "ipc/1.2");
    ASSERT_TRUE(h10["payload"].contains("supported_schemas") && h10["payload"]["supported_schemas"].is_array());
    EXPECT_EQ(h10["payload"]["supported_schemas"].size(), 3u);
    const auto h11 = h.Call11("HELLO");
    EXPECT_EQ(h11["schema_version"], "ipc/1.1");
    EXPECT_EQ(h11["payload"]["negotiated_version"], "ipc/1.1");
    EXPECT_EQ(nlohmann::json::parse(h.disp.HandleRawRequest(MakeEnv("ipc/2.0", "PING", h.ts)))["payload"]["error_code"], "UNSUPPORTED_SCHEMA_VERSION");
    EXPECT_EQ(h.Call10("OVERRIDE_SAFETY")["payload"]["error_code"], "FORBIDDEN_SAFETY_OVERRIDE");
    EXPECT_EQ(h.Call11("BYPASS_SHIELD_NOW")["payload"]["error_code"], "FORBIDDEN_SAFETY_OVERRIDE");

    // 2. Group B1 (9 cmds): Program Catalog CRUD, CAS, SHA-256, Archive, Tombstone (0 file deletions), Compile
    EXPECT_EQ(h.Call11("PROGRAM_CATALOG_CREATE", {{"program_id", "CON"}})["type"], "ERROR");
    const auto pc1 = h.Call11("PROGRAM_CATALOG_CREATE", {{"program_id", "seam_krl"}, {"name", "Seam KRL"}, {"dialect", "KRL_SRC"}, {"src_source", "DEF MAIN()\n$OUT[2]=TRUE\nEND\n"}});
    ASSERT_EQ(pc1["type"], "PROGRAM_CREATED");
    EXPECT_EQ(pc1["schema_version"], "ipc/1.1");
    EXPECT_EQ(pc1["payload"]["saved_revision"], 1u);
    ASSERT_EQ(h.Call11("PROGRAM_CATALOG_DUPLICATE", {{"source_program_id", "seam_krl"}, {"target_program_id", "seam_copy"}, {"target_name", "Copy"}})["type"], "PROGRAM_DUPLICATED");
    ASSERT_EQ(h.Call11("PROGRAM_CATALOG_RENAME", {{"program_id", "seam_copy"}, {"new_program_id", "seam_moved"}, {"new_name", "Moved"}})["type"], "PROGRAM_RENAMED");
    EXPECT_TRUE(std::filesystem::exists(h.base / "tools" / "programs" / "seam_copy.prog.json"));  // Tombstone preserved on disk!

    const auto src_get = h.Call11("PROGRAM_SOURCE_GET", {{"program_id", "seam_krl"}});
    ASSERT_EQ(src_get["type"], "PROGRAM_SOURCE");
    EXPECT_EQ(h.Call11("PROGRAM_SOURCE_SAVE", {{"program_id", "seam_krl"}, {"expected_revision", 99u}, {"src_source", "DEF MAIN()\nEND\n"}})["payload"]["error_code"], "PREFLIGHT_STALE");
    EXPECT_EQ(h.Call11("PROGRAM_SOURCE_SAVE", {{"program_id", "seam_krl"}, {"expected_revision", 1u}, {"expected_sha256", "deadbeef"}, {"src_source", "DEF MAIN()\nEND\n"}})["payload"]["error_code"], "INVALID_PAYLOAD");
    const auto saved = h.Call11("PROGRAM_SOURCE_SAVE", {{"program_id", "seam_krl"}, {"expected_revision", 1u}, {"src_source", "DEF MAIN()\nPTP_REL {A1 3.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n"}});
    ASSERT_EQ(saved["type"], "PROGRAM_SOURCE_SAVED");
    EXPECT_EQ(saved["payload"]["saved_revision"], 2u);

    const auto arch = h.Call11("PROGRAM_CATALOG_ARCHIVE", {{"program_id", "seam_moved"}, {"archived", true}});
    ASSERT_EQ(arch["type"], "PROGRAM_ARCHIVED");
    EXPECT_EQ(arch["payload"]["archive_sha256"].get<std::string>().size(), 64u);
    EXPECT_EQ(h.Call11("PROGRAM_CATALOG_LIST", {{"include_archived", false}})["payload"]["programs"].size(), 1u);
    EXPECT_EQ(h.Call11("PROGRAM_CATALOG_DELETE", {{"program_id", "seam_moved"}, {"expected_revision", 1u}})["payload"]["error_code"], "PREFLIGHT_STALE");
    ASSERT_EQ(h.Call11("PROGRAM_CATALOG_DELETE", {{"program_id", "seam_moved"}, {"expected_revision", 2u}})["type"], "PROGRAM_DELETED");
    EXPECT_TRUE(std::filesystem::exists(h.base / "tools" / "programs" / "seam_moved.prog.json"));  // 0 physical file deletion!
    EXPECT_EQ(h.Call11("PROGRAM_CATALOG_LIST", {{"include_deleted", true}})["payload"]["programs"].size(), 3u);
    EXPECT_EQ(h.Call11("COMPILE_BURST_PROGRAM", {{"program_id", "seam_krl"}})["type"], "BURST_PROGRAM_COMPILED");
    EXPECT_EQ(h.Call11("COMPILE_BURST_PROGRAM", {{"src_source", "DEF BAD()\nWHILE TRUE\nENDWHILE\nEND\n"}})["payload"]["error_code"], "PREFLIGHT_FAILED");

    // 3. Group B3 (10 cmds): Nabot 1..99 Weave/Recipe CAS CRUD + Foreign Key default_weave_id + DryRun/Ack
    EXPECT_EQ(h.Call11("WELD_WEAVE_CATALOG_UPSERT", {{"slot", 0}, {"weave_id", "bad0"}})["type"], "ERROR");
    EXPECT_EQ(h.Call11("WELD_WEAVE_CATALOG_UPSERT", {{"slot", 100}, {"weave_id", "bad100"}})["type"], "ERROR");
    const auto wv1 = h.Call11("WELD_WEAVE_CATALOG_UPSERT", {{"slot", 1}, {"weave_id", "wv_sin_1"}, {"weave_type", 2}, {"amplitude_mm", 1.2}, {"wavelength_mm", 12.0}});
    ASSERT_EQ(wv1["type"], "WELD_WEAVE_UPSERTED");
    EXPECT_EQ(wv1["payload"]["pattern"], "SINUSOIDAL");
    EXPECT_EQ(h.Call11("WELD_WEAVE_CATALOG_UPSERT", {{"slot", 2}, {"weave_id", "wv_sin_1"}, {"weave_type", 1}})["payload"]["error_code"], "INVALID_PAYLOAD");  // Duplicate weave_id
    ASSERT_EQ(h.Call11("WELD_WEAVE_CATALOG_GET", {{"slot", 1}})["type"], "WELD_WEAVE_ENTRY");
    EXPECT_EQ(h.Call11("WELD_WEAVE_CATALOG_LIST")["payload"]["weaves"].size(), 1u);

    // Foreign key check: recipe referencing missing weave rejected fail-closed
    EXPECT_EQ(h.Call11("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 1}, {"recipe_id", "r_root"}, {"default_weave_id", "wv_missing"}, {"wire_feed_mm_min", 5500.0}, {"voltage_v", 20.5}, {"current_a", 170.0}, {"travel_speed_mm_s", 14.0}})["payload"]["error_code"], "PREFLIGHT_FAILED");
    const auto rc1 = h.Call11("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 1}, {"recipe_id", "r_root"}, {"default_weave_id", "wv_sin_1"}, {"wire_feed_mm_min", 5500.0}, {"voltage_v", 20.5}, {"current_a", 170.0}, {"travel_speed_mm_s", 14.0}});
    ASSERT_EQ(rc1["type"], "WELD_RECIPE_UPSERTED");
    EXPECT_EQ(rc1["payload"]["default_weave_id"], "wv_sin_1");
    EXPECT_EQ(h.Call11("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 1}, {"expected_revision", 0u}, {"wire_feed_mm_min", 5600.0}, {"voltage_v", 20.5}, {"current_a", 170.0}, {"travel_speed_mm_s", 14.0}})["payload"]["error_code"], "PREFLIGHT_STALE");
    ASSERT_EQ(h.Call11("WELD_RECIPE_CATALOG_GET", {{"slot", 1}})["payload"]["default_weave_id"], "wv_sin_1");
    EXPECT_EQ(h.Call11("WELD_RECIPE_CATALOG_LIST")["payload"]["recipes"].size(), 1u);

    // Foreign key ON DELETE / ON RENAME RESTRICT: cannot delete or rename weave while active recipe references it!
    EXPECT_EQ(h.Call11("WELD_WEAVE_CATALOG_DELETE", {{"slot", 1}, {"expected_revision", 1u}})["payload"]["error_code"], "PREFLIGHT_FAILED");
    EXPECT_EQ(h.Call11("WELD_WEAVE_CATALOG_UPSERT", {{"slot", 1}, {"expected_revision", 1u}, {"weave_id", "wv_renamed"}, {"weave_type", 2}})["payload"]["error_code"], "PREFLIGHT_FAILED");
    ASSERT_EQ(h.Call11("WELD_RECIPE_CATALOG_DELETE", {{"slot", 1}, {"expected_revision", 1u}})["type"], "WELD_RECIPE_DELETED");
    ASSERT_EQ(h.Call11("WELD_WEAVE_CATALOG_DELETE", {{"slot", 1}, {"expected_revision", 1u}})["type"], "WELD_WEAVE_DELETED");
    EXPECT_TRUE(std::filesystem::exists(h.base / "tools" / "nabot" / "recipes_v1.json"));
    EXPECT_TRUE(std::filesystem::exists(h.base / "tools" / "nabot" / "weaves_v1.json"));

    // Re-seed slot 2 weave + recipe for backup/restore test
    ASSERT_EQ(h.Call11("WELD_WEAVE_CATALOG_UPSERT", {{"slot", 2}, {"weave_id", "wv_tri_2"}, {"weave_type", 1}, {"amplitude_mm", 1.5}, {"wavelength_mm", 10.0}})["type"], "WELD_WEAVE_UPSERTED");
    ASSERT_EQ(h.Call11("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 2}, {"recipe_id", "r_cap"}, {"default_weave_id", "wv_tri_2"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 15.0}})["type"], "WELD_RECIPE_UPSERTED");
    ASSERT_EQ(h.Call11("WELD_SET_DRY_RUN", {{"dry_run", true}})["payload"]["dry_run"], true);
    ASSERT_EQ(h.Call11("WELD_ACK_INTERRUPT", {{"operator_confirmed", true}, {"prepare_overlap_restart", true}})["payload"]["seam_overlap_restart_ready"], true);

    // 4. Group B2 & B4: Commission, BCO/BlockSelect/StepMode, Safe IO fail-closed, User Role, SHA-256 Backup/Restore
    ASSERT_EQ(h.Call10("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(h.Call10("START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), jobs::MotionStatus::OK);

    ASSERT_EQ(h.Call11("SELECT_PROGRAM_BCO", {{"program_id", "seam_krl"}, {"bco_confirmed", false}})["payload"]["orchestrator_state"], "LOADED_BCO_REQUIRED");
    ASSERT_EQ(h.Call11("BLOCK_SELECT_LINE", {{"line_no", 2u}, {"bco_confirmed", true}})["payload"]["bco_complete"], true);
    ASSERT_EQ(h.Call11("STEP_MODE_SET", {{"step_mode", "#MSTEP"}})["payload"]["step_mode"], "MSTEP");
    ASSERT_EQ(h.Call11("STEP_MODE_SET", {{"step_mode", "#GO"}})["payload"]["step_mode"], "GO");
    ASSERT_EQ(h.Call11("GET_BACKWARD_TRACE_STATE")["type"], "BACKWARD_TRACE_STATE");
    ASSERT_EQ(h.Call11("GET_CALLER_STACK")["type"], "CALLER_STACK");
    ASSERT_EQ(h.Call11("GET_INTERRUPT_TABLE")["type"], "INTERRUPT_TABLE");
    ASSERT_EQ(h.Call10("STOP_JOB")["type"], "JOB_STOPPED");

    // Configure SPS.SUB owning $OUT[3], verify SET_DIGITAL_OUTPUT_SAFE fail-closed in AUTO/EXT & on SPS-owned pin
    ASSERT_EQ(h.Call10("CONFIGURE_SUBMIT_TASK", {{"rules", nlohmann::json::array({{{"rule_id", "r3"}, {"raw_statement", "$OUT[3]=TRUE"}, {"op", "SET_CONST"}, {"target_out_pin", 3}, {"const_val", true}}})}})["type"], "SUBMIT_TASK_CONFIGURED");
    EXPECT_EQ(h.Call11("GET_DIGITAL_IO_BANK")["payload"]["submit_owned_out_mask64"], (1ULL << 2));
    ASSERT_EQ(h.Call11("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 5}, {"value", true}})["type"], "DIGITAL_OUTPUT_UPDATED");
    EXPECT_EQ(h.Call11("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 3}, {"value", false}})["payload"]["error_code"], "PREFLIGHT_FAILED");  // SPS.SUB-owned!
    ASSERT_EQ(h.Call10("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_EQ(h.Call11("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 5}, {"value", false}})["payload"]["error_code"], "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call10("CONFIGURE_AUT_EXT_CELL", {{"aut_ext_enabled", true}, {"move_enable_input_index", 12}, {"pgno_type", "BINARY"}, {"pgno_fbit", 1}, {"pgno_length", 4}, {"pgno_parity", "NONE"}, {"pgno_allowlist", {{{"pgno", 1}, {"job_id", "seam_krl"}}}}})["type"], "AUT_EXT_CELL_CONFIGURED");
    EXPECT_EQ(h.Call11("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 5}, {"value", false}})["payload"]["error_code"], "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call10("CONFIGURE_AUT_EXT_CELL", {{"aut_ext_enabled", false}, {"move_enable_input_index", 12}, {"pgno_type", "BINARY"}, {"pgno_fbit", 1}, {"pgno_length", 4}, {"pgno_parity", "NONE"}, {"pgno_allowlist", {{{"pgno", 1}, {"job_id", "seam_krl"}}}}})["type"], "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(h.Call10("SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call10("CONTROL_SUBMIT_STATE", {{"action", "deselect"}})["type"], "SUBMIT_STATE_UPDATED");

    // Auth role switching & RESTORE role gate (OPERATOR rejected, EXPERT/ADMIN allowed)
    const auto bk_pre = h.Call11("CREATE_CONTROLLER_BACKUP", {{"backup_id", "bk_role_chk"}});
    ASSERT_EQ(bk_pre["type"], "CONTROLLER_BACKUP_CREATED");
    EXPECT_EQ(h.Call11("RESTORE_CONTROLLER_BACKUP", {{"backup_id", "bk_role_chk"}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", "wrong"}})["payload"]["error_code"], "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "kuka_expert"}})["payload"]["user_role"], "EXPERT");
    ASSERT_EQ(h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", "kuka_admin"}})["payload"]["user_role"], "ADMIN");
    EXPECT_EQ(h.Call11("GET_STATUS")["payload"]["user_role"], "ADMIN");

    // Backup + SHA-256 verification + Restore (requires T1 + IDLE)
    const auto bk = h.Call11("CREATE_CONTROLLER_BACKUP", {{"backup_id", "bk_gold"}});
    ASSERT_EQ(bk["type"], "CONTROLLER_BACKUP_CREATED");
    const std::string man_sha = bk["payload"]["manifest_sha256"];
    ASSERT_EQ(h.Call11("PROGRAM_CATALOG_DELETE", {{"program_id", "seam_krl"}})["type"], "PROGRAM_DELETED");
    ASSERT_EQ(h.Call11("WELD_RECIPE_CATALOG_DELETE", {{"slot", 2}})["type"], "WELD_RECIPE_DELETED");

    const auto bk_bad = h.Call11("CREATE_CONTROLLER_BACKUP", {{"backup_id", "bk_tampered"}});
    ASSERT_EQ(bk_bad["type"], "CONTROLLER_BACKUP_CREATED");
    { std::ofstream out(h.base / "tools" / "backups" / "bk_tampered" / "snapshot.json", std::ios::binary | std::ios::trunc); out << "{\"schema_version\":\"controller-backup-snapshot/1.1\",\"tampered\":true}"; }
    EXPECT_EQ(h.Call11("RESTORE_CONTROLLER_BACKUP", {{"backup_id", "bk_tampered"}})["payload"]["error_code"], "PREFLIGHT_FAILED");

    ASSERT_EQ(h.Call10("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_EQ(h.Call11("RESTORE_CONTROLLER_BACKUP", {{"backup_id", "bk_gold"}})["payload"]["error_code"], "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call10("SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call11("RESTORE_CONTROLLER_BACKUP", {{"backup_id", "bk_gold"}, {"expected_manifest_sha256", man_sha}})["type"], "CONTROLLER_BACKUP_RESTORED");
    EXPECT_EQ(h.Call11("PROGRAM_SOURCE_GET", {{"program_id", "seam_krl"}})["type"], "PROGRAM_SOURCE");
    EXPECT_EQ(h.Call11("WELD_RECIPE_CATALOG_GET", {{"slot", 2}})["payload"]["default_weave_id"], "wv_tri_2");

    // 5. Round-1 R3 Safety Regressions: [B-01], [M-02]/[M-7], [M-03], [M-1], [M-2]
    const auto q_home = h.runner.CurrentAllJointPositions();
    auto q_reach = q_home; q_reach[0] += 0.08; q_reach[1] -= 0.04;
    std::array<double, 3> xyz_r{}, rpy_r{};
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(h.runner.Package(), h.jobs.ActiveToolSnapshot(), q_reach, xyz_r, rpy_r));

    // Spec [M-02] & Code [M-7]: default_weave_id from slot #2 attached to reachable SLIN -> MUST reject with WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP!
    {
        char slin_src[512]{};
        std::snprintf(slin_src, sizeof(slin_src),
                      "DEF S_WV()\n  ArcStart(\"#2\")\n  SLIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  ArcEnd()\nEND\n",
                      xyz_r[0], xyz_r[1], xyz_r[2], rpy_r[2] / kDegToRad, rpy_r[1] / kDegToRad, rpy_r[0] / kDegToRad);
        ASSERT_EQ(h.Call11("SELECT_PROGRAM_BCO", {{"program_id", "slin_wv"}, {"src_source", slin_src}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        const auto sres = h.Call11("START_JOB", {{"allow_t1_dry_run", true}});
        ASSERT_EQ(sres["type"], "ERROR");
        EXPECT_EQ(sres["payload"]["error_code"], "PREFLIGHT_FAILED");
        EXPECT_NE(sres["payload"]["detail"].get<std::string>().find("WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP"), std::string::npos) << sres.dump();
        ASSERT_EQ(h.Call10("STOP_JOB")["type"], "JOB_STOPPED");
    }

    // Spec [M-03] & [R2-M2]: P4 OBB scene captured on ScanToWeldCoordinator MUST be plumbed with live monotonic clock (both COLLISION_REJECTED & SCENE_STALE)!
    {
        const uint64_t fresh_ns = dataplane::DefaultMonotonicNowNs();
        planning::ValidatedSceneView sc{}; sc.valid = true; sc.ts_ns = fresh_ns;
        planning::SceneObbInBase obb{}; obb.obstacle_id = "ipc_clamp"; obb.kind = "fixture";
        obb.center_base_mm = xyz_r; obb.half_extents_mm = {8.0, 8.0, 8.0};
        sc.obstacles_base.push_back(obb);
        h.ctx.Scan()->CaptureSceneSnapshot(sc, fresh_ns);
        char lin_src[512]{};
        std::snprintf(lin_src, sizeof(lin_src),
                      "DEF P4_CHK()\n  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\nEND\n",
                      xyz_r[0], xyz_r[1], xyz_r[2], rpy_r[2] / kDegToRad, rpy_r[1] / kDegToRad, rpy_r[0] / kDegToRad);
        ASSERT_EQ(h.Call11("SELECT_PROGRAM_BCO", {{"program_id", "p4_ipc"}, {"src_source", lin_src}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        const auto p4r = h.Call11("START_JOB", {{"allow_t1_dry_run", true}});
        ASSERT_EQ(p4r["type"], "ERROR");
        EXPECT_EQ(p4r["payload"]["error_code"], "PREFLIGHT_FAILED");
        EXPECT_NE(p4r["payload"]["detail"].get<std::string>().find("COLLISION_REJECTED"), std::string::npos) << p4r.dump();

        // Stale scene (60s old > 2s default max_scene_age_ns) with 0 obstacles MUST reject with SCENE_STALE!
        const uint64_t stale_ns = (fresh_ns > 60000000000ULL) ? (fresh_ns - 60000000000ULL) : 1ULL;
        planning::ValidatedSceneView sc_stale{}; sc_stale.valid = true; sc_stale.ts_ns = stale_ns;
        h.ctx.Scan()->CaptureSceneSnapshot(sc_stale, stale_ns);
        ASSERT_EQ(h.Call11("SELECT_PROGRAM_BCO", {{"program_id", "p4_stale"}, {"src_source", lin_src}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        const auto st_r = h.Call11("START_JOB", {{"allow_t1_dry_run", true}});
        ASSERT_EQ(st_r["type"], "ERROR");
        EXPECT_EQ(st_r["payload"]["error_code"], "PREFLIGHT_FAILED");
        EXPECT_NE(st_r["payload"]["detail"].get<std::string>().find("SCENE_STALE"), std::string::npos) << st_r.dump();

        h.ctx.Scan()->CaptureSceneSnapshot({}, 0ULL);
        ASSERT_EQ(h.Call10("STOP_JOB")["type"], "JOB_STOPPED");
    }

    // Spec [B-01] + Code [M-1] + Code [M-2]: Live Burst weld -> GET_WELD_STATE truthful, WELD_ARC_START/SET_WELD_RECIPE/WEAVE_CONFIG BUSY,
    // WELD_ARC_STOP kills live Burst arc immediately, WELD_SET_DRY_RUN blocked while PAUSED, and off-path jog blocks #BSTEP with BCO_REQUIRED!
    {
        ASSERT_EQ(h.Call11("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 3}, {"recipe_id", "r_live_ipc"}, {"wire_speed_m_min", 5.4}, {"voltage_v", 20.0}, {"current_a", 165.0}, {"travel_speed_mm_s", 14.0}})["type"], "WELD_RECIPE_UPSERTED");
        ASSERT_EQ(h.Call11("WELD_SET_DRY_RUN", {{"dry_run", false}})["type"], "WELD_DRY_RUN_UPDATED");
        char wsrc[512]{};
        std::snprintf(wsrc, sizeof(wsrc),
                      "DEF LIVE_IPC()\n  $VEL.CP = 0.060\n  ArcStart(\"#3\")\n  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  ArcEnd()\nEND\n",
                      xyz_r[0], xyz_r[1], xyz_r[2], rpy_r[2] / kDegToRad, rpy_r[1] / kDegToRad, rpy_r[0] / kDegToRad);
        ASSERT_EQ(h.Call11("SELECT_PROGRAM_BCO", {{"program_id", "live_ipc"}, {"src_source", wsrc}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        ASSERT_EQ(h.Call10("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
        ASSERT_EQ(h.Call11("START_JOB")["type"], "JOB_STARTED");
        for (int k = 0; k < 65; ++k) ASSERT_TRUE(h.ctx.StepOrchestratorCycle());

        const auto ws_live = h.Call10("GET_WELD_STATE")["payload"];
        EXPECT_EQ(ws_live["weld_state"], "ARC_ACTIVE");
        EXPECT_TRUE(ws_live["arc_cmd"].get<bool>());
        EXPECT_TRUE(ws_live["arc_on"].get<bool>());
        EXPECT_TRUE(ws_live["orchestrator_owned"].get<bool>());
        EXPECT_EQ(h.Call10("WELD_ARC_START")["payload"]["error_code"], "BUSY");
        EXPECT_EQ(h.Call10("SET_WELD_RECIPE", {{"recipe_id", "x"}})["payload"]["error_code"], "BUSY");
        EXPECT_EQ(h.Call10("WEAVE_CONFIG", {{"pattern", "NONE"}})["payload"]["error_code"], "BUSY");

        const auto ws_stop = h.Call10("WELD_ARC_STOP");
        ASSERT_EQ(ws_stop["type"], "WELD_STATE");
        EXPECT_FALSE(ws_stop["payload"]["arc_cmd"].get<bool>());
        EXPECT_FALSE(ws_stop["payload"]["arc_on"].get<bool>());
        EXPECT_FALSE(h.Call11("GET_STATUS")["payload"]["arc_enable_cmd"].get<bool>());
        for (int k = 0; k < 400 && h.Call11("GET_STATUS")["payload"]["orchestrator_state"] != "PAUSED"; ++k) ASSERT_TRUE(h.ctx.StepOrchestratorCycle());
        ASSERT_EQ(h.Call11("GET_STATUS")["payload"]["orchestrator_state"], "PAUSED");

        // Code [M-2] & Spec [R2-M4]: Cannot toggle WELD_SET_DRY_RUN or delete recipe while PAUSED in seam!
        EXPECT_EQ(h.Call11("WELD_SET_DRY_RUN", {{"dry_run", true}})["payload"]["error_code"], "BUSY");
        EXPECT_EQ(h.Call11("WELD_RECIPE_CATALOG_DELETE", {{"slot", 3}})["payload"]["error_code"], "BUSY");

        // Code [M-1] & [R2-M3]: Off-path jog in T1 MUST set bco_complete=false, bco_required_for_forward=true,
        // and reject STEP_BACKWARD_HOLD_LEASE AND RESUME_JOB with MODE_FORBIDDEN / BCO_REQUIRED!
        ASSERT_EQ(h.Call10("SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
        ASSERT_EQ(h.Call10("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", -0.05}, {"speed_scale", 0.20}})["type"], "JOG_JOINT_ACK");
        ASSERT_EQ(h.runner.RunUntilSettled(5000ULL), jobs::MotionStatus::OK);
        EXPECT_FALSE(h.Call11("GET_STATUS")["payload"]["bco_complete"].get<bool>());
        EXPECT_TRUE(h.Call11("GET_BACKWARD_TRACE_STATE")["payload"]["bco_required_for_forward"].get<bool>());
        EXPECT_EQ(h.Call10("RESUME_JOB")["payload"]["detail"], "BCO_REQUIRED");
        ASSERT_EQ(h.Call10("ACK_BACKWARD_WARNING", {{"operator_confirmed", true}})["type"], "BACKWARD_WARNING_ACKED");
        const auto bstep_rej = h.Call11("STEP_BACKWARD_HOLD_LEASE", {{"lease_ms", 100}, {"speed_mm_s", 50.0}});
        EXPECT_EQ(bstep_rej["payload"]["error_code"], "MODE_FORBIDDEN");
        EXPECT_EQ(bstep_rej["payload"]["detail"], "BCO_REQUIRED");
        ASSERT_EQ(h.Call10("STOP_JOB")["type"], "JOB_STOPPED");

        // Spec [R2-M3] / Code [R2-M2] / [R3-M1] / [R3-m1]: #BSTEP blocked in WAITING_IO, ext_start blocked in PAUSED, $USER_SAF open cuts WAITING_IO in AUTO!
        ASSERT_EQ(h.Call11("SELECT_PROGRAM_BCO", {{"program_id", "wait_saf"}, {"src_source", "DEF W()\n  WAIT FOR $IN[11]==TRUE\n  $OUT[12]=TRUE\nEND\n"}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        ASSERT_EQ(h.Call11("START_JOB")["type"], "JOB_STARTED");
        EXPECT_EQ(h.Call11("GET_STATUS")["payload"]["orchestrator_state"], "WAITING_IO");
        EXPECT_EQ(h.Call11("STEP_BACKWARD_HOLD_LEASE", {{"lease_ms", 100}, {"speed_mm_s", 50.0}})["payload"]["error_code"], "BUSY");
        ASSERT_EQ(h.Call10("PAUSE_JOB")["type"], "JOB_PAUSED");
        EXPECT_EQ(h.Call10("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", true}, {"ext_start", true}, {"pgno_bits", 1}})["payload"]["error_code"], "BUSY");
        EXPECT_EQ(h.Call10("CONFIGURE_AUT_EXT_CELL", {{"aut_ext_enabled", true}})["payload"]["error_code"], "BUSY");
        ASSERT_EQ(h.Call10("STOP_JOB")["type"], "JOB_STOPPED");
        ASSERT_EQ(h.Call11("SELECT_PROGRAM_BCO", {{"program_id", "wait_saf"}, {"src_source", "DEF W()\n  WAIT FOR $IN[11]==TRUE\n  $OUT[12]=TRUE\nEND\n"}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        ASSERT_EQ(h.Call10("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
        ASSERT_EQ(h.Call11("START_JOB")["type"], "JOB_STARTED");
        EXPECT_EQ(h.Call11("GET_STATUS")["payload"]["orchestrator_state"], "WAITING_IO");
        ASSERT_EQ(h.Call10("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", false}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}})["type"], "AUT_EXT_PLC_STEPPED");
        EXPECT_EQ(h.Call11("GET_STATUS")["payload"]["orchestrator_state"], "IDLE");
        ASSERT_EQ(h.Call10("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}})["type"], "AUT_EXT_PLC_STEPPED");
        ASSERT_EQ(h.Call10("SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");

        // Spec [R2-M4] & Code [R2-M4]: Active configured recipe cannot be deleted while IDLE; backup/restore preserves lateral_dir_base, clears BstepRing, rejects out-of-range restored weave!
        ASSERT_EQ(h.Call11("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 4}, {"recipe_id", "r_act_idle"}, {"activate", true}, {"wire_feed_mm_min", 5400.0}, {"voltage_v", 20.0}, {"current_a", 160.0}, {"travel_speed_mm_s", 14.0}})["type"], "WELD_RECIPE_UPSERTED");
        EXPECT_EQ(h.Call11("WELD_RECIPE_CATALOG_DELETE", {{"slot", 4}})["payload"]["error_code"], "BUSY");
        ASSERT_EQ(h.Call11("WELD_WEAVE_CATALOG_UPSERT", {{"slot", 5}, {"weave_id", "wv_lat_5"}, {"pattern", "SINUSOIDAL"}, {"amplitude_mm", 2.0}, {"wavelength_mm", 12.0}, {"lateral_dir_base", {0.0, 0.0, 1.0}}})["type"], "WELD_WEAVE_UPSERTED");
        const auto bk_lat = h.Call11("CREATE_CONTROLLER_BACKUP", {{"backup_id", "bk_lat"}});
        ASSERT_EQ(bk_lat["type"], "CONTROLLER_BACKUP_CREATED");
        ASSERT_EQ(h.Call11("WELD_WEAVE_CATALOG_DELETE", {{"slot", 5}})["type"], "WELD_WEAVE_DELETED");
        const uint64_t clr_before = h.Call11("GET_BACKWARD_TRACE_STATE")["payload"]["clear_count"].get<uint64_t>();
        ASSERT_EQ(h.Call11("RESTORE_CONTROLLER_BACKUP", {{"backup_id", "bk_lat"}})["type"], "CONTROLLER_BACKUP_RESTORED");
        EXPECT_GT(h.Call11("GET_BACKWARD_TRACE_STATE")["payload"]["clear_count"].get<uint64_t>(), clr_before);
        const auto w5 = h.Call11("WELD_WEAVE_CATALOG_GET", {{"slot", 5}})["payload"]["lateral_dir_base"];
        EXPECT_NEAR(w5[2].get<double>(), 1.0, 1e-6);

        // Tamper restored weave amplitude_mm to -5.0 WITH valid SHA-256 manifest -> MUST reject backup_nabot_snapshot_corrupt!
        {
            const auto bdir = h.base / "tools" / "backups" / "bk_bad_range";
            ASSERT_EQ(h.Call11("CREATE_CONTROLLER_BACKUP", {{"backup_id", "bk_bad_range"}})["type"], "CONTROLLER_BACKUP_CREATED");
            std::string sraw; ASSERT_TRUE(ipc::CellSharedContext::ReadFileUtf8(bdir / "snapshot.json", sraw));
            auto sj = nlohmann::json::parse(sraw);
            for (auto& ws : sj["nabot"]["weaves_doc"]["slots"]) if (ws["slot"] == 5) ws["amplitude_mm"] = -5.0;
            const std::string bad_s = sj.dump(2);
            const std::string bad_sha = planning::ComputeSha256Hex(bad_s.data(), bad_s.size());
            const std::string bad_m = nlohmann::json{{"schema_version", "controller-backup-manifest/1.1"}, {"backup_id", "bk_bad_range"}, {"created_ts_ms", 1}, {"snapshot_sha256", bad_sha}}.dump(2);
            { std::ofstream o1(bdir / "snapshot.json", std::ios::binary | std::ios::trunc); o1 << bad_s; }
            { std::ofstream o2(bdir / "manifest.json", std::ios::binary | std::ios::trunc); o2 << bad_m; }
            EXPECT_EQ(h.Call11("RESTORE_CONTROLLER_BACKUP", {{"backup_id", "bk_bad_range"}})["payload"]["error_code"], "PREFLIGHT_FAILED");
        }
    }
}

TEST(IpcV11ModulesAndCompatR3, E2eZmqDaemonKrlSkillFlowIsrArcKillBstepLeaseAndIpc10Compat) {
    const auto base = MakeScratch("zmq_e2e");
    ipc::ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
    cfg.jobs_dir = base / "jobs";
    cfg.tools_dir = base / "tools";
    cfg.data_root = base / "data";
    cfg.session_id = "sess_b21_u5";
    cfg.operator_id = "op_u5";
    cfg.cycle_sleep_us = 1000;
    cfg.pub_heartbeat_cycles = 25;
    cfg.initial_model_id = "robot_package_e2_valid";
    cfg.disk_probe_fn = [](const std::filesystem::path&) noexcept -> dataplane::DiskSpaceSample { return {1000000000ULL, 500000000ULL, true}; };

    ipc::ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), ipc::DaemonStatus::OK);
    zmq::context_t zctx(1);
    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 10;
    auto r10 = [&](const std::string& t, nlohmann::json pl = nlohmann::json::object()) { return SendZmq(req, MakeEnv("ipc/1.0", t, ts, std::move(pl))); };
    auto r11 = [&](const std::string& t, nlohmann::json pl = nlohmann::json::object()) { return SendZmq(req, MakeEnv("ipc/1.1", t, ts, std::move(pl))); };

    // 1. 100% ipc/1.0 backward compatibility: homing + teach + JobManager run + Wave 4..8 state queries
    EXPECT_EQ(r10("HELLO")["schema_version"], "ipc/1.0");
    ASSERT_EQ(r10("START_HOMING")["type"], "HOMING_STATE");
    for (int i = 0; i < 300 && !r10("GET_STATUS")["payload"].value("is_homed", false); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_TRUE(r10("GET_STATUS")["payload"].value("is_homed", false));
    ASSERT_EQ(r10("RECORD_WAYPOINT", {{"kind", "JOINT"}, {"speed_scale", 0.20}})["type"], "WAYPOINT_RECORDED");
    ASSERT_EQ(r10("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.05}, {"speed_scale", 0.15}})["type"], "JOG_JOINT_ACK");
    for (int i = 0; i < 200 && r10("GET_STATUS")["payload"].value("runner_state", "") != "IDLE"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_EQ(r10("RECORD_WAYPOINT", {{"kind", "JOINT"}, {"speed_scale", 0.20}})["type"], "WAYPOINT_RECORDED");
    ASSERT_EQ(r10("SAVE_TEACH_PATH", {{"job_id", "legacy_v10_job"}, {"clear_after_save", true}})["type"], "TEACH_PATH_SAVED");
    ASSERT_EQ(r10("LOAD_JOB", {{"job_id", "legacy_v10_job"}})["type"], "JOB_LOADED");
    ASSERT_EQ(r10("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    for (int i = 0; i < 300 && r10("GET_STATUS")["payload"].value("job_state", "") != "COMPLETED"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_EQ(r10("GET_STATUS")["payload"]["job_state"], "COMPLETED");
    for (const char* q : {"GET_DATAPLANE_STATE", "GET_CALIBRATION_STATE", "GET_SCAN_STATE", "GET_EXTERNAL_AXES", "GET_SEAM_TRACKING_STATE", "GET_WAVE7_CELL_SPLINE_STATE", "GET_WAVE8_CELL_OPS_STATE"}) {
        const auto qr = r10(q);
        EXPECT_EQ(qr["schema_version"], "ipc/1.0") << q;
        EXPECT_TRUE(qr["payload"].value("ok", false)) << q;
    }

    // 2. E2E ZMQ Daemon KRL Weld + INTERRUPT BRAKE + KRL_ISR_RESUME Arc-Kill (0 arc leak, PostFlow preserved)
    ASSERT_EQ(r11("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 1}, {"recipe_id", "nabot_r1"}, {"wire_feed_mm_min", 5600.0}, {"voltage_v", 20.5}, {"current_a", 170.0}, {"travel_speed_mm_s", 15.0}, {"postflow_ms", 40u}})["type"], "WELD_RECIPE_UPSERTED");
    const auto jp = r10("GET_JOINT_POSITIONS")["payload"];
    const auto q_cur_v = jp["q_rad"].get<std::vector<double>>();
    std::array<double, 11> q_tgt{};
    for (std::size_t i = 0; i < std::min<std::size_t>(q_cur_v.size(), 11u); ++i) q_tgt[i] = q_cur_v[i];
    q_tgt[0] += 0.10; q_tgt[1] -= 0.05;
    jobs::SimulatedFeedbackPort sfb{};
    jobs::MotionSimRunner srun(sfb);
    ASSERT_EQ(srun.LoadRobotPackageFromFile(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml"), jobs::MotionStatus::OK);
    const auto& pkg = srun.Package();
    const jobs::ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    std::array<double, 3> xyz_end{}, rpy_end{};
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(pkg, tool, q_tgt, xyz_end, rpy_end));

    char krl_buf[1536]{};
    std::snprintf(krl_buf, sizeof(krl_buf),
                  "DEF ZMQ_ISR_WELD()\n"
                  "  INTERRUPT DECL 10 WHEN $IN[7]==TRUE DO TOUCH_ISR()\n"
                  "  INTERRUPT ON 10\n"
                  "  $VEL.CP = 0.035\n"
                  "  ArcStart(\"#1\")\n"
                  "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n"
                  "  ArcEnd()\n"
                  "  $OUT[8] = TRUE\n"
                  "END\n"
                  "DEF TOUCH_ISR()\n"
                  "  INTERRUPT OFF 10\n"
                  "  BRAKE\n"
                  "  LIN_REL {X 0.0, Y 0.0, Z 10.0, A 0.0, B 0.0, C 0.0}\n"
                  "  RESUME\n"
                  "END\n",
                  xyz_end[0], xyz_end[1], xyz_end[2], rpy_end[2] / kDegToRad, rpy_end[1] / kDegToRad, rpy_end[0] / kDegToRad);

    ASSERT_EQ(r11("WELD_SET_DRY_RUN", {{"dry_run", false}})["type"], "WELD_DRY_RUN_UPDATED");
    ASSERT_EQ(r10("CONTROL_SUBMIT_STATE", {{"action", "step"}, {"digital_in_mask64", 0ULL}})["type"], "SUBMIT_STATE_UPDATED");
    ASSERT_EQ(r11("SELECT_PROGRAM_BCO", {{"program_id", "zmq_isr_krl"}, {"src_source", krl_buf}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(r10("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(r11("START_JOB")["type"], "JOB_STARTED");

    bool saw_live_arc = false;
    for (int i = 0; i < 300; ++i) {
        const auto st = r11("GET_STATUS")["payload"];
        if (st.value("arc_enable_cmd", false)) { saw_live_arc = true; EXPECT_FALSE(st.value("power_source_locked_off", true)); break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_TRUE(saw_live_arc);
    EXPECT_EQ(r11("GET_INTERRUPT_TABLE")["payload"]["entries"].size(), 1u);

    // Fire $IN[7] over ZMQ and verify monotonic arc-kill drop (0 blind window, 0 re-ignition ticks through BRAKE + LIN_REL + KRL_ISR_RESUME)!
    ASSERT_EQ(r10("CONTROL_SUBMIT_STATE", {{"action", "step"}, {"digital_in_mask64", (1ULL << 6)}})["type"], "SUBMIT_STATE_UPDATED");
    int arc_leak_polls = 0; bool saw_arc_dropped = false;
    const auto t_irq0 = std::chrono::steady_clock::now();
    double drop_ms = 999.0;
    for (int i = 0; i < 400; ++i) {
        const auto st = r11("GET_STATUS")["payload"];
        const bool arc_on = st.value("arc_enable_cmd", false);
        if (!arc_on && !saw_arc_dropped) {
            saw_arc_dropped = true;
            drop_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_irq0).count();
        } else if (saw_arc_dropped && arc_on) {
            ++arc_leak_polls;
        }
        if (st.value("orchestrator_state", "") == "COMPLETED" && !st.value("postflow_gas_active", true)) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
    }
    const auto post_isr_st = r11("GET_STATUS")["payload"];
    EXPECT_TRUE(saw_arc_dropped);
    EXPECT_LT(drop_ms, 80.0);
    EXPECT_EQ(arc_leak_polls, 0);
    EXPECT_EQ(post_isr_st.value("orchestrator_state", ""), "COMPLETED");
    EXPECT_EQ(post_isr_st.value("burst_fault_code", "ERR"), "");
    EXPECT_FALSE(post_isr_st.value("arc_enable_cmd", true));
    EXPECT_TRUE(post_isr_st.value("power_source_locked_off", false));
    EXPECT_NE(r11("GET_DIGITAL_IO_BANK")["payload"].value("digital_out_mask64", 0ULL) & (1ULL << 7), 0ULL);

    // 3. E2E ZMQ Daemon SkillFlow + #BSTEP Deadman Lease Timeout < 250 ms & BCO Forward Lock
    ASSERT_EQ(r10("SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    const nlohmann::json sf_doc = {
        {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_bstep"},
        {"nodes", nlohmann::json::array({
            {{"node_id", "sf_out"}, {"type", "set_out"}, {"pin", 6}, {"val", true}},
            {{"node_id", "sf_rel"}, {"type", "ptp_rel"}, {"vel_scale", 0.22}, {"target_q_deg", {-8.0, 4.0, 0.0, 0.0, 0.0, 0.0}}}
        })}
    };
    ASSERT_EQ(r11("SELECT_PROGRAM_BCO", {{"program_id", "sf_bstep"}, {"dialect", "SKILL_FLOW_JSON"}, {"skill_flow_json", sf_doc.dump()}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(r11("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    for (int i = 0; i < 300 && r11("GET_STATUS")["payload"].value("orchestrator_state", "") != "COMPLETED"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_EQ(r11("GET_STATUS")["payload"]["orchestrator_state"], "COMPLETED");
    EXPECT_EQ(r11("GET_STATUS")["payload"]["active_span"]["dialect"], "SKILL_FLOW_JSON");
    const uint64_t out_before = r11("GET_DIGITAL_IO_BANK")["payload"].value("digital_out_mask64", 0ULL);
    EXPECT_NE(out_before & (1ULL << 5), 0ULL);

    ASSERT_EQ(r11("STEP_MODE_SET", {{"step_mode", "#BSTEP"}})["type"], "STEP_MODE_UPDATED");
    ASSERT_EQ(r10("ACK_BACKWARD_WARNING", {{"operator_confirmed", true}})["type"], "BACKWARD_WARNING_ACKED");
    EXPECT_EQ(r11("STEP_BACKWARD_HOLD_LEASE", {{"lease_ms", 260}, {"speed_mm_s", 60.0}})["payload"]["error_code"], "INVALID_PAYLOAD");
    const auto blease = r11("STEP_BACKWARD_HOLD_LEASE", {{"lease_ms", 90}, {"speed_mm_s", 60.0}});
    ASSERT_EQ(blease["type"], "BACKWARD_HOLD_LEASED");

    // Let Deadman lease (< 250 ms) expire without renewal -> must auto-brake to IDLE within < 250 ms!
    const auto t_wait0 = std::chrono::steady_clock::now();
    bool lease_cleared = false;
    for (int i = 0; i < 45; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        const auto bs = r11("GET_BACKWARD_TRACE_STATE")["payload"];
        const auto st = r11("GET_STATUS")["payload"];
        if (!bs.value("lease_active", true) && st.value("runner_state", "") == "IDLE") { lease_cleared = true; break; }
    }
    const double stop_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_wait0).count();
    EXPECT_TRUE(lease_cleared);
    EXPECT_LT(stop_ms, 245.0);  // Verified < 250 ms Deadman stop!
    EXPECT_EQ(r11("GET_DIGITAL_IO_BANK")["payload"].value("digital_out_mask64", 0ULL), out_before);  // $OUT preserved!
    EXPECT_TRUE(r11("GET_BACKWARD_TRACE_STATE")["payload"].value("bco_required_for_forward", false));
    ASSERT_EQ(r11("STEP_MODE_SET", {{"step_mode", "#GO"}})["type"], "STEP_MODE_UPDATED");
    ASSERT_EQ(r11("BLOCK_SELECT_LINE", {{"line_no", 1u}, {"bco_confirmed", false}})["type"], "BLOCK_LINE_SELECTED");
    EXPECT_EQ(r11("START_JOB", {{"allow_t1_dry_run", true}})["payload"]["error_code"], "MODE_FORBIDDEN");  // BCO required!
    ASSERT_EQ(r11("SELECT_PROGRAM_BCO", {{"bco_confirm_only", true}})["type"], "PROGRAM_BCO_SELECTED");

    req.close();
    ASSERT_EQ(host.Stop(), ipc::DaemonStatus::OK);
    EXPECT_TRUE(std::filesystem::exists(base / "data" / "sessions" / "sess_b21_u5" / "joint_states.jsonl"));
}

TEST(IpcV11ModulesAndCompatR3, PropertyCasMonotonicityForeignKeyAndSafeIoInvariants) {
    InMemHarness h("prop_v11");
    ASSERT_EQ(h.Call10("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(h.Call10("START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call10("CONFIGURE_SUBMIT_TASK", {{"rules", nlohmann::json::array({{{"rule_id", "s4"}, {"raw_statement", "$OUT[4]=TRUE"}, {"op", "SET_CONST"}, {"target_out_pin", 4}, {"const_val", true}}})}})["type"], "SUBMIT_TASK_CONFIGURED");
    ASSERT_EQ(h.Call11("PROGRAM_CATALOG_CREATE", {{"program_id", "p_cas"}, {"src_source", "DEF MAIN()\nEND\n"}})["type"], "PROGRAM_CREATED");

    uint64_t prog_rev = 1;
    std::mt19937 rng(0xB2105AAu);
    for (int step = 0; step < 260; ++step) {
        const uint32_t op = rng() % 6u;
        if (op == 0u) {
            const uint64_t exp = (rng() % 2u == 0u) ? prog_rev : (prog_rev + 1ULL + (rng() % 5u));
            const auto r = h.Call11("PROGRAM_SOURCE_SAVE", {{"program_id", "p_cas"}, {"expected_revision", exp}, {"src_source", "DEF MAIN()\n; rev " + std::to_string(step) + "\nEND\n"}});
            if (exp == prog_rev) { ASSERT_EQ(r["type"], "PROGRAM_SOURCE_SAVED"); EXPECT_EQ(r["payload"]["saved_revision"], ++prog_rev); }
            else EXPECT_EQ(r["payload"]["error_code"], "PREFLIGHT_STALE");
        } else if (op == 1u) {
            const int sl = 1 + static_cast<int>(rng() % 4u);
            (void)h.Call11("WELD_WEAVE_CATALOG_UPSERT", {{"slot", sl}, {"weave_id", "wv_" + std::to_string(sl)}, {"weave_type", static_cast<int>(rng() % 3u)}, {"amplitude_mm", 1.2}, {"wavelength_mm", 10.0}});
        } else if (op == 2u) {
            const int sl = 1 + static_cast<int>(rng() % 4u);
            const std::string wid = (rng() % 3u == 0u) ? "wv_nonexistent" : ("wv_" + std::to_string(1 + (rng() % 4u)));
            (void)h.Call11("WELD_RECIPE_CATALOG_UPSERT", {{"slot", sl}, {"recipe_id", "rc_" + std::to_string(sl)}, {"default_weave_id", wid}, {"wire_feed_mm_min", 5200.0}, {"voltage_v", 20.0}, {"current_a", 165.0}, {"travel_speed_mm_s", 14.0}});
        } else if (op == 3u) {
            (void)h.Call11("WELD_WEAVE_CATALOG_DELETE", {{"slot", 1 + static_cast<int>(rng() % 4u)}});
        } else if (op == 4u) {
            const char* modes[] = {"MANUAL_T1", "AUTO", "EXT"};
            (void)h.Call10("SET_OPERATION_MODE", {{"mode", modes[rng() % 3u]}});
        } else {
            const uint64_t pin = (rng() % 2u == 0u) ? 4ULL : (1ULL + (rng() % 8u));
            const auto io_before = h.Call11("GET_DIGITAL_IO_BANK")["payload"];
            const auto r = h.Call11("SET_DIGITAL_OUTPUT_SAFE", {{"pin", pin}, {"value", (rng() & 1u) != 0u}});
            if (h.runner.Mode() == jobs::OperationMode::AUTO || h.runner.Mode() == jobs::OperationMode::EXT || pin == 4ULL) {
                EXPECT_EQ(r["type"], "ERROR");
                EXPECT_EQ(h.Call11("GET_DIGITAL_IO_BANK")["payload"]["robot_out_mask64"], io_before["robot_out_mask64"]);
            }
        }
        // Foreign-key invariant: every active recipe's default_weave_id MUST exist in active weaves!
        const auto wlist = h.Call11("WELD_WEAVE_CATALOG_LIST")["payload"]["weaves"];
        const auto rlist = h.Call11("WELD_RECIPE_CATALOG_LIST")["payload"]["recipes"];
        for (const auto& rj : rlist) {
            const std::string dw = rj.value("default_weave_id", "");
            if (dw.empty()) continue;
            bool found = false;
            for (const auto& wj : wlist) if (wj.value("weave_id", "") == dw && !wj.value("deleted", true)) found = true;
            ASSERT_TRUE(found) << "Broken foreign key default_weave_id=" << dw;
        }
    }
}

TEST(IpcV11ModulesAndCompatR3, FuzzTenThousandAdversarialIpcV10AndV11RequestsZeroCrashZeroThrow) {
    InMemHarness h("fuzz10k");
    ASSERT_EQ(h.Call10("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(h.Call10("START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), jobs::MotionStatus::OK);

    static const char* const kCmds[] = {
        "PROGRAM_CATALOG_LIST", "PROGRAM_CATALOG_CREATE", "PROGRAM_CATALOG_DUPLICATE", "PROGRAM_CATALOG_RENAME",
        "PROGRAM_CATALOG_DELETE", "PROGRAM_CATALOG_ARCHIVE", "PROGRAM_SOURCE_GET", "PROGRAM_SOURCE_SAVE",
        "COMPILE_BURST_PROGRAM", "SELECT_PROGRAM_BCO", "BLOCK_SELECT_LINE", "STEP_MODE_SET",
        "STEP_BACKWARD_HOLD_LEASE", "GET_BACKWARD_TRACE_STATE", "WELD_RECIPE_CATALOG_LIST", "WELD_RECIPE_CATALOG_GET",
        "WELD_RECIPE_CATALOG_UPSERT", "WELD_RECIPE_CATALOG_DELETE", "WELD_WEAVE_CATALOG_LIST", "WELD_WEAVE_CATALOG_GET",
        "WELD_WEAVE_CATALOG_UPSERT", "WELD_WEAVE_CATALOG_DELETE", "WELD_SET_DRY_RUN", "WELD_ACK_INTERRUPT",
        "GET_CALLER_STACK", "GET_INTERRUPT_TABLE", "GET_DIGITAL_IO_BANK", "SET_DIGITAL_OUTPUT_SAFE",
        "AUTH_SWITCH_USER_ROLE", "CREATE_CONTROLLER_BACKUP", "RESTORE_CONTROLLER_BACKUP", "HELLO", "GET_STATUS", "BYPASS_ESTOP"
    };
    std::string deep_sf = R"({"schema_version":"skill-flow/1.0","nodes":[)";
    for (int d = 0; d < 40; ++d) deep_sf += R"({"type":"if","cond":{"const_val":true},"then_nodes":[)";
    deep_sf += R"({"type":"wait_sec","sec":0.01})";
    for (int d = 0; d < 40; ++d) deep_sf += "]}";
    deep_sf += "]}";
    const std::string bad_type_sf = R"({"schema_version":"skill-flow/1.0","program_id":12345,"nodes":[{"type":"wait_sec","node_id":99,"sec":"bad"}]})";

    std::mt19937 rng(0xB2105F0u);
    for (int i = 0; i < 10200; ++i) {
        std::string raw;
        const uint32_t r = rng();
        if (i % 16 == 0) {
            raw = (r & 1u) ? "{malformed_json_v11" : R"({"schema_version":"ipc/9.9","type":"PING","correlation_id":"x","ts_ms":1,"payload":{}})";
        } else if (i % 37 == 0) {
            raw = MakeEnv("ipc/1.1", (r & 1u) ? "COMPILE_BURST_PROGRAM" : "SELECT_PROGRAM_BCO", h.ts,
                          {{"dialect", "SKILL_FLOW_JSON"}, {"skill_flow_json", (r & 2u) ? deep_sf : bad_type_sf}});
        } else {
            const char* ver = (r & 1u) ? "ipc/1.1" : "ipc/1.0";
            const char* cmd = kCmds[(i % 8 != 0 && (r % 34u == 1u || r % 34u == 29u)) ? 27u : (r % 34u)];
            nlohmann::json pl = {{"slot", static_cast<int>(r % 110u) - 3}, {"program_id", (r & 4u) ? "../bad" : ("p_" + std::to_string(r % 4u))},
                                 {"expected_revision", r % 3u}, {"pin", r % 70u}, {"value", (r & 8u) != 0u}, {"lease_ms", r % 320u},
                                 {"speed_mm_s", (r & 16u) ? -5.0 : 120.0}, {"role", (r & 32u) ? "ADMIN" : "BOGUS"}, {"passcode", (r & 64u) ? nlohmann::json(123) : nlohmann::json("x")},
                                 {"backup_id", (r & 128u) ? "NUL" : "bk_missing"}};
            raw = MakeEnv(ver, cmd, h.ts, std::move(pl));
        }
        const auto rep = nlohmann::json::parse(h.disp.HandleRawRequest(raw), nullptr, false);
        ASSERT_TRUE(rep.is_object() && rep.contains("schema_version") && rep.contains("type"));
    }
    EXPECT_EQ(h.Call11("PING")["type"], "PONG");
}

TEST(IpcV11ModulesAndCompatR3, TimingDispatchV11AndOrchestratorTickLatency) {
    InMemHarness h("timing_v11");
    ASSERT_EQ(h.Call10("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(h.Call10("START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call11("SELECT_PROGRAM_BCO", {{"program_id", "tm_prog"}, {"src_source", "DEF M()\nPTP_REL {A1 12.0, A2 -6.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n"}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(h.Call11("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");

    for (int w = 0; w < 6; ++w) { (void)h.Call11("GET_STATUS"); (void)h.Call11("GET_DIGITAL_IO_BANK"); (void)h.Call11("GET_BACKWARD_TRACE_STATE"); (void)h.ctx.StepOrchestratorCycle(); }
    std::vector<double> disp_us, tick_us;
    disp_us.reserve(500);
    tick_us.reserve(500);
    for (int i = 0; i < 500; ++i) {
        const std::string req_s = MakeEnv("ipc/1.1", (i % 3 == 0) ? "GET_STATUS" : ((i % 3 == 1) ? "GET_DIGITAL_IO_BANK" : "GET_BACKWARD_TRACE_STATE"), h.ts);
        const auto d0 = std::chrono::steady_clock::now();
        const std::string out = h.disp.HandleRawRequest(req_s);
        const auto d1 = std::chrono::steady_clock::now();
        ASSERT_FALSE(out.empty());
        disp_us.push_back(std::chrono::duration<double, std::micro>(d1 - d0).count());

        const auto s0 = std::chrono::steady_clock::now();
        ASSERT_TRUE(h.ctx.StepOrchestratorCycle());
        const auto s1 = std::chrono::steady_clock::now();
        tick_us.push_back(std::chrono::duration<double, std::micro>(s1 - s0).count());
    }
    std::sort(disp_us.begin(), disp_us.end());
    std::sort(tick_us.begin(), tick_us.end());
    const double disp_p50 = disp_us[250], disp_p99 = disp_us[495];
    const double tick_p50 = tick_us[250], tick_p99 = tick_us[495];
    std::printf("[B21_U5_TIMING_US] ipc_p50=%.1f ipc_p99=%.1f tick_p50=%.1f tick_p99=%.1f\n", disp_p50, disp_p99, tick_p50, tick_p99);
    EXPECT_LT(tick_p50, 150.0);
    EXPECT_LT(tick_p99, 800.0);
    EXPECT_LT(disp_p50, 500.0);
    EXPECT_LT(disp_p99, 15000.0);
}

// KABOT-IPC-CAPS-U1/U2 contract tests: verify ipc/1.0, ipc/1.1, and ipc/1.2 version negotiation,
// capability discovery, backend identity decoupling, and forward-compatibility invariants.
TEST(IpcV11ModulesAndCompatR3, KabotIpcCapsU1_HelloVersionNegotiationForwardCompatAndSafetyTraps) {
    InMemHarness h("u1_hello_baseline");

    // 1. Exact HELLO contract on ipc/1.0, ipc/1.1, and ipc/1.2 (updated in KABOT-IPC-CAPS-U2 D2-A)
    const auto h10 = h.Call10("HELLO");
    ASSERT_EQ(h10["type"], "HELLO_ACK");
    EXPECT_EQ(h10["schema_version"], "ipc/1.0");
    EXPECT_TRUE(h10["payload"].value("ok", false));
    EXPECT_EQ(h10["payload"]["negotiated_version"], "ipc/1.0");
    EXPECT_EQ(h10["payload"]["server_max_version"], "ipc/1.2");
    EXPECT_EQ(h10["payload"]["client_version"], "ipc/1.0");
    EXPECT_EQ(h10["payload"]["supported_schemas"], nlohmann::json::array({"ipc/1.0", "ipc/1.1", "ipc/1.2"}));

    const auto h11 = h.Call11("HELLO");
    ASSERT_EQ(h11["type"], "HELLO_ACK");
    EXPECT_EQ(h11["schema_version"], "ipc/1.1");
    EXPECT_TRUE(h11["payload"].value("ok", false));
    EXPECT_EQ(h11["payload"]["negotiated_version"], "ipc/1.1");
    EXPECT_EQ(h11["payload"]["server_max_version"], "ipc/1.2");
    EXPECT_EQ(h11["payload"]["client_version"], "ipc/1.1");
    EXPECT_EQ(h11["payload"]["supported_schemas"], nlohmann::json::array({"ipc/1.0", "ipc/1.1", "ipc/1.2"}));

    // U2 contract: HELLO_ACK exposes the 4-group capabilities object while keeping top-level backward-compat fields intact.
    ASSERT_TRUE(h11["payload"].contains("capabilities") && h11["payload"]["capabilities"].is_object());
    EXPECT_TRUE(h11["payload"]["capabilities"].contains("morphology"));
    EXPECT_TRUE(h11["payload"]["capabilities"].contains("process"));
    EXPECT_TRUE(h11["payload"]["capabilities"].contains("backend"));
    EXPECT_TRUE(h11["payload"]["capabilities"].contains("control_authority"));

    // 2. ipc/1.2 and future minor on major 1 (ipc/1.3, ipc/1.99): clamped to server_max_version (ipc/1.2),
    // echoing client_version so future minor clients detect server 1.2 fallback cleanly.
    for (const char* future_ver : {"ipc/1.2", "ipc/1.3", "ipc/1.99"}) {
        const auto rep = nlohmann::json::parse(h.disp.HandleRawRequest(MakeEnv(future_ver, "HELLO", h.ts)), nullptr, false);
        ASSERT_EQ(rep["type"], "HELLO_ACK") << future_ver;
        EXPECT_EQ(rep["schema_version"], "ipc/1.2") << future_ver;
        EXPECT_TRUE(rep["payload"].value("ok", false)) << future_ver;
        EXPECT_EQ(rep["payload"]["negotiated_version"], "ipc/1.2") << future_ver;
        EXPECT_EQ(rep["payload"]["server_max_version"], "ipc/1.2") << future_ver;
        EXPECT_EQ(rep["payload"]["client_version"], future_ver) << future_ver;
        EXPECT_EQ(rep["payload"]["supported_schemas"], nlohmann::json::array({"ipc/1.0", "ipc/1.1", "ipc/1.2"})) << future_ver;
    }

    // 3. Forward-compatible extra fields in both top-level envelope and HELLO payload are ignored without error.
    for (const char* ver : {"ipc/1.0", "ipc/1.1", "ipc/1.2"}) {
        ++h.ts;
        const std::string cid = "u1-ext-" + std::to_string(h.ts);
        const std::string raw = nlohmann::json{
            {"schema_version", ver},
            {"type", "HELLO"},
            {"correlation_id", cid},
            {"ts_ms", h.ts},
            {"client_identity", {{"client_id", "tp_kuka_01"}, {"client_kind", "HMI_PENDANT"}}},
            {"authority_token", "future-lease-token"},
            {"payload", {
                {"client_id", "tp_kuka_01"},
                {"client_kind", "HMI_PENDANT"},
                {"requested_capabilities", nlohmann::json::array({"morphology", "backend", "process", "control_authority"})},
                {"lease_ttl_ms", 500}
            }}
        }.dump();
        const auto rep = nlohmann::json::parse(h.disp.HandleRawRequest(raw), nullptr, false);
        const std::string expected_ver = ver;
        ASSERT_EQ(rep["type"], "HELLO_ACK") << ver;
        EXPECT_EQ(rep["correlation_id"], cid) << ver;
        EXPECT_EQ(rep["schema_version"], expected_ver) << ver;
        EXPECT_EQ(rep["payload"]["negotiated_version"], expected_ver) << ver;
        EXPECT_EQ(rep["payload"]["client_version"], ver) << ver;
        EXPECT_FALSE(rep.contains("client_identity")) << ver;
        EXPECT_FALSE(rep.contains("authority_token")) << ver;
    }

    // 4. Unsupported major versions fail closed with UNSUPPORTED_SCHEMA_VERSION.
    for (const char* bad_major : {"ipc/0.9", "ipc/2.0", "ipc/99.0"}) {
        for (const char* cmd : {"HELLO", "PING"}) {
            const auto rep = nlohmann::json::parse(h.disp.HandleRawRequest(MakeEnv(bad_major, cmd, h.ts)), nullptr, false);
            EXPECT_EQ(rep["type"], "ERROR") << bad_major << " " << cmd;
            EXPECT_FALSE(rep["payload"].value("ok", true)) << bad_major << " " << cmd;
            EXPECT_EQ(rep["payload"]["error_code"], "UNSUPPORTED_SCHEMA_VERSION") << bad_major << " " << cmd;
        }
    }

    // 5. Missing and malformed schema_version fail closed with exact error codes.
    {
        const std::string missing_sv = nlohmann::json{
            {"type", "HELLO"}, {"correlation_id", "miss-sv"}, {"ts_ms", ++h.ts}, {"payload", nlohmann::json::object()}
        }.dump();
        const auto rep = nlohmann::json::parse(h.disp.HandleRawRequest(missing_sv), nullptr, false);
        EXPECT_EQ(rep["type"], "ERROR");
        EXPECT_EQ(rep["payload"]["error_code"], "MISSING_SCHEMA_VERSION");
    }
    for (const nlohmann::json& bad_sv : {nlohmann::json(11), nlohmann::json(nullptr), nlohmann::json(""),
                                         nlohmann::json("v1.1"), nlohmann::json("ipc/1"), nlohmann::json("ipc/1."),
                                         nlohmann::json("ipc/.1"), nlohmann::json("ipc/1.a"), nlohmann::json("ipc/1.1.0")}) {
        const std::string raw = nlohmann::json{
            {"schema_version", bad_sv}, {"type", "HELLO"}, {"correlation_id", "bad-sv"},
            {"ts_ms", ++h.ts}, {"payload", nlohmann::json::object()}
        }.dump();
        const auto rep = nlohmann::json::parse(h.disp.HandleRawRequest(raw), nullptr, false);
        EXPECT_EQ(rep["type"], "ERROR") << bad_sv.dump();
        EXPECT_EQ(rep["payload"]["error_code"], "INVALID_SCHEMA_VERSION") << bad_sv.dump();
    }

    // 6. Safety override attempts remain unconditionally forbidden across ipc/1.0, ipc/1.1, and ipc/1.2 even as ADMIN.
    ASSERT_EQ(h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", "kuka_admin"}})["payload"]["user_role"], "ADMIN");
    for (const char* ver : {"ipc/1.0", "ipc/1.1", "ipc/1.2"}) {
        for (const char* cmd : {"OVERRIDE_SAFETY", "BYPASS_ESTOP", "CLEAR_ESTOP", "DISABLE_SHIELD"}) {
            const auto rep = nlohmann::json::parse(h.disp.HandleRawRequest(MakeEnv(ver, cmd, h.ts)), nullptr, false);
            EXPECT_EQ(rep["type"], "ERROR") << ver << " " << cmd;
            EXPECT_EQ(rep["payload"]["error_code"], "FORBIDDEN_SAFETY_OVERRIDE") << ver << " " << cmd;
            EXPECT_EQ(rep["payload"]["detail"], "hardware_safety_owned") << ver << " " << cmd;
        }
    }
}

TEST(IpcV11ModulesAndCompatR3, KabotIpcCapsU1_BackendIdentityAndCia402SimulationCouplingGap) {
    InMemHarness h("u1_backend_gap");
    ASSERT_EQ(h.Call10("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(h.Call10("START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), jobs::MotionStatus::OK);

    const auto st = h.Call11("GET_STATUS");
    const auto io = h.Call11("GET_IO_STATE");
    const auto w8 = h.Call11("GET_WAVE8_CELL_OPS_STATE");
    const auto rtq = h.Call11("GET_RT_QUALIFICATION_SNAPSHOT");
    ASSERT_EQ(st["type"], "STATUS");
    ASSERT_EQ(io["type"], "IO_STATE");
    ASSERT_EQ(w8["type"], "WAVE8_CELL_OPS_STATE");
    ASSERT_EQ(rtq["type"], "RT_QUALIFICATION_SNAPSHOT");

    // U2 contract: STATUS exposes explicit backend identity decoupled from simulated CiA-402 supervision flags.
    EXPECT_EQ(st["payload"].value("backend_kind", ""), "SIMULATED");
    EXPECT_EQ(st["payload"].value("driver_family", ""), "SIMULATED_DRIVE");
    EXPECT_EQ(st["payload"].value("execution_model", ""), "CYCLIC_SETPOINT");
    EXPECT_FALSE(st["payload"].value("hardware_validated", true));
    for (const auto* msg : {&io, &w8}) {
        const auto& pl = (*msg)["payload"];
        EXPECT_FALSE(pl.contains("backend_kind")) << (*msg)["type"];
        EXPECT_FALSE(pl.contains("driver_family")) << (*msg)["type"];
        EXPECT_FALSE(pl.contains("execution_model")) << (*msg)["type"];
        EXPECT_FALSE(pl.contains("hardware_validated")) << (*msg)["type"];
    }

    // Default simulation baseline: CiA-402 supervision starts disarmed and RT qualification is false.
    EXPECT_FALSE(w8["payload"].value("cia402_armed", true));
    EXPECT_FALSE(w8["payload"].value("cia402_fault_latched", true));
    EXPECT_FALSE(w8["payload"].value("hard_rt_qualified", true));
    EXPECT_FALSE(rtq["payload"].value("hard_rt_qualified", true));
    EXPECT_FALSE(rtq["payload"].value("host_os", "").empty());
#ifdef _WIN32
    EXPECT_FALSE(w8["payload"].value("preempt_rt_detected", true));
    EXPECT_FALSE(rtq["payload"].value("preempt_rt_detected", true));
#endif

    // Characterization of the CiA-402/simulation coupling gap: STEP_CIA402_DRIVE_STATE can arm and latch faults
    // on SimulatedFeedbackPort with zero physical hardware, explaining why HMI must not infer HW backend from CiA-402 flags.
    const auto armed = h.Call11("STEP_CIA402_DRIVE_STATE", {
        {"controlword_0x6040", 0x0006u}, {"dc_bus_ready", true}, {"arm_supervision", true}, {"sim_hw_fault_pin", false}
    });
    ASSERT_EQ(armed["type"], "CIA402_DRIVE_STEPPED");
    EXPECT_TRUE(armed["payload"].value("cia402_armed", false));
    const auto w8_armed_rep = h.Call11("GET_WAVE8_CELL_OPS_STATE");
    ASSERT_EQ(w8_armed_rep["type"], "WAVE8_CELL_OPS_STATE");
    const auto& w8_armed = w8_armed_rep["payload"];
    EXPECT_TRUE(w8_armed.value("cia402_armed", false));
    EXPECT_FALSE(w8_armed.value("cia402_fault_latched", true));
    EXPECT_FALSE(w8_armed.value("hard_rt_qualified", true));

    const auto faulted = h.Call11("STEP_CIA402_DRIVE_STATE", {
        {"controlword_0x6040", 0x0000u}, {"dc_bus_ready", true}, {"arm_supervision", true}, {"sim_hw_fault_pin", true}
    });
    ASSERT_EQ(faulted["type"], "CIA402_DRIVE_STEPPED");
    EXPECT_TRUE(faulted["payload"].value("fault_latched", false));
    const auto w8_fault_rep = h.Call11("GET_WAVE8_CELL_OPS_STATE");
    ASSERT_EQ(w8_fault_rep["type"], "WAVE8_CELL_OPS_STATE");
    const auto& w8_fault = w8_fault_rep["payload"];
    EXPECT_TRUE(w8_fault.value("cia402_armed", false));
    EXPECT_TRUE(w8_fault.value("cia402_fault_latched", false));

    // SELECT_ROBOT_MODEL resets simulated CiA-402 state back to disarmed/unfaulted.
    ASSERT_EQ(h.Call11("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    const auto w8_reset_rep = h.Call11("GET_WAVE8_CELL_OPS_STATE");
    ASSERT_EQ(w8_reset_rep["type"], "WAVE8_CELL_OPS_STATE");
    const auto& w8_reset = w8_reset_rep["payload"];
    EXPECT_FALSE(w8_reset.value("cia402_armed", true));
    EXPECT_FALSE(w8_reset.value("cia402_fault_latched", true));
}
}  // namespace
