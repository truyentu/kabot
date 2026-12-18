#include "robotcontroller/ipc/CellSharedContext.hpp"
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

std::atomic<uint64_t> g_u2_caps_id{1ULL};

std::filesystem::path MakeScratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("kabot_caps_u2_" + std::string(tag) + "_" +
                    std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_u2_caps_id.fetch_add(1ULL)));
    for (const char* sub : {"pkgs", "jobs", "tools", "data", "pins"}) {
        std::filesystem::create_directories(d / sub);
    }
    return d;
}

void CopyFixturesAndSynthesizeVariants(const std::filesystem::path& pkgs_dir) {
    for (const auto& entry : std::filesystem::directory_iterator(ROBOTCONTROLLER_FIXTURE_DIR)) {
        if (entry.path().extension() == ".yaml") {
            std::filesystem::copy_file(entry.path(), pkgs_dir / entry.path().filename(),
                                       std::filesystem::copy_options::overwrite_existing);
        }
    }
    // 1. Synthetic 5-DOF+E1 (gantry PPPRR + 1 rotary positioner): allow_seam_offset=true, arm_dof=5, ext=1.
    {
        std::ifstream src(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "ndof_gantry_ppprr_5dof.yaml", std::ios::binary);
        ASSERT_TRUE(src.is_open());
        const std::string ext_block =
            "external_axes:\n"
            "  base_xyz_mm: [1200, 0, 300]\n"
            "  base_rpy_deg: [0, 0, 0]\n"
            "  faceplate_xyz_mm: [0, 0, 100]\n"
            "  faceplate_rpy_deg: [0, 0, 0]\n"
            "  joints:\n"
            "    - name: pos_rot\n"
            "      type: rotary\n"
            "      role: positioner\n"
            "      home_deg: 0.0\n"
            "      urdf: {origin_xyz_mm: [0, 0, 100], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}\n"
            "      limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 120, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}\n";
        std::string content, line;
        bool inserted = false;
        while (std::getline(src, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (!inserted && line == "safety:") {
                content += ext_block;
                inserted = true;
            }
            content += line;
            content.push_back('\n');
        }
        ASSERT_TRUE(inserted);
        std::ofstream out(pkgs_dir / "kabot_synth_5dof_e1.yaml", std::ios::binary | std::ios::trunc);
        ASSERT_TRUE(out.is_open());
        out << content;
        out.flush();
        ASSERT_TRUE(out.good());
    }
    // 2. Synthetic pure 6R DH with allow_seam_offset=true (num_external_axes=0) -> laser_seam_tracking=true.
    {
        std::ifstream src(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml", std::ios::binary);
        ASSERT_TRUE(src.is_open());
        std::string content, line;
        bool inserted_seam = false;
        while (std::getline(src, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            content += line;
            content.push_back('\n');
            if (!inserted_seam && line == "safety:") {
                content += "  allow_seam_offset: true\n";
                inserted_seam = true;
            }
        }
        ASSERT_TRUE(inserted_seam);
        std::ofstream out(pkgs_dir / "legacy_6r_seam.yaml", std::ios::binary | std::ios::trunc);
        ASSERT_TRUE(out.is_open());
        out << content;
        out.flush();
        ASSERT_TRUE(out.good());
    }
    // 3. Synthetic legacy 6R+2 (8-DOF) with allow_seam_offset=true: legacy 8-DOF RPC=true, laser_seam_tracking=false (IsArm6Package requires ext==0).
    {
        const std::string k8 =
            "name: legacy_6r_pos2_seam\n"
            "kinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: ["
            "{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},"
            "{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
            "{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
            "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
            "{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
            "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n"
            "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: ["
            "{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},"
            "{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n"
            "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, allow_seam_offset: true, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
        std::ofstream out(pkgs_dir / "legacy_6r_pos2_seam.yaml", std::ios::binary | std::ios::trunc);
        ASSERT_TRUE(out.is_open());
        out << k8;
        out.flush();
        ASSERT_TRUE(out.good());
    }
}

std::string MakeEnv(const char* ver, const std::string& type, int64_t& ts, nlohmann::json pl = nlohmann::json::object()) {
    ++ts;
    return nlohmann::json{{"schema_version", ver}, {"type", type}, {"correlation_id", "u2-" + std::to_string(ts)},
                          {"ts_ms", ts}, {"payload", std::move(pl)}}.dump();
}

nlohmann::json SendZmq(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    const auto ok = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(ok.has_value());
    return ok.has_value() ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json{};
}

struct InMemU2Harness {
    std::filesystem::path base;
    SimulatedFeedbackPort fb{};
    welding::SimulatedWeldProcessPort wp{};
    MotionSimRunner runner{fb};
    JobManager jobs{runner};
    IpcWorkspaceConfig ws;
    WeldWorkflowCoordinator weld;
    CellSharedContext ctx;
    IpcDispatcher disp;
    int64_t ts = 1;

    explicit InMemU2Harness(const char* tag)
        : base(MakeScratch(tag)),
          ws{base / "pkgs", base / "jobs", base / "tools"},
          weld(runner, jobs, wp, ws, nullptr),
          ctx(runner, jobs, &weld, ws, "", nullptr, 150u, nullptr, "", true, &wp),
          disp(runner, jobs, ws, nullptr) {
        CopyFixturesAndSynthesizeVariants(base / "pkgs");
        wp.SetGasPressureOk(true);
        disp.SetWeldCoordinator(&weld);
        disp.SetCellContext(&ctx);
    }
    ~InMemU2Harness() {
        std::error_code ec;
        std::filesystem::remove_all(base, ec);
    }

    nlohmann::json Call(const char* ver, const std::string& t, nlohmann::json pl = nlohmann::json::object()) {
        return nlohmann::json::parse(disp.HandleRawRequest(MakeEnv(ver, t, ts, std::move(pl))), nullptr, false);
    }
};

TEST(KabotIpcCapsU2Test, FailClosedBackendNormalizationAndSchemaNegotiationEdges) {
    // 1. SIMULATED always forces CYCLIC_SETPOINT & hardware_validated=false even if caller requests otherwise.
    const auto sim_n = NormalizeBackendDescriptor({ControllerBackendKind::SIMULATED, ExecutionModelKind::SEGMENT_STREAM, true});
    EXPECT_EQ(sim_n.backend_kind, ControllerBackendKind::SIMULATED);
    EXPECT_EQ(sim_n.execution_model, ExecutionModelKind::CYCLIC_SETPOINT);
    EXPECT_FALSE(sim_n.hardware_validated);
    EXPECT_STREQ(DriverFamilyForBackend(sim_n.backend_kind), "SIMULATED_DRIVE");

    // 2. ETHERCAT_CIA402 enforces CYCLIC_SETPOINT & hardware_validated=false under PENDING_LINUX_HW.
    const auto ec_n = NormalizeBackendDescriptor({ControllerBackendKind::ETHERCAT_CIA402, ExecutionModelKind::SEGMENT_STREAM, true});
    EXPECT_EQ(ec_n.backend_kind, ControllerBackendKind::ETHERCAT_CIA402);
    EXPECT_EQ(ec_n.execution_model, ExecutionModelKind::CYCLIC_SETPOINT);
    EXPECT_FALSE(ec_n.hardware_validated);
    EXPECT_STREQ(DriverFamilyForBackend(ec_n.backend_kind), "ETHERCAT_CIA402");

    // 3. SMC606_STREAM enforces SEGMENT_STREAM & hardware_validated=false under PENDING_LINUX_HW.
    const auto smc_n = NormalizeBackendDescriptor({ControllerBackendKind::SMC606_STREAM, ExecutionModelKind::CYCLIC_SETPOINT, true});
    EXPECT_EQ(smc_n.backend_kind, ControllerBackendKind::SMC606_STREAM);
    EXPECT_EQ(smc_n.execution_model, ExecutionModelKind::SEGMENT_STREAM);
    EXPECT_FALSE(smc_n.hardware_validated);
    EXPECT_STREQ(DriverFamilyForBackend(smc_n.backend_kind), "SMC606_IEC");

    // 4. Out-of-range enum value fails closed to SIMULATED / CYCLIC_SETPOINT / hardware_validated=false.
    const auto unk_n = NormalizeBackendDescriptor({static_cast<ControllerBackendKind>(99), static_cast<ExecutionModelKind>(77), true});
    EXPECT_EQ(unk_n.backend_kind, ControllerBackendKind::SIMULATED);
    EXPECT_EQ(unk_n.execution_model, ExecutionModelKind::CYCLIC_SETPOINT);
    EXPECT_FALSE(unk_n.hardware_validated);

    // 4b. BuildBackendIdentityJson mirrors normalized descriptor across all backend kinds + invalid enum.
    const auto sim_j = BuildBackendIdentityJson({ControllerBackendKind::SIMULATED, ExecutionModelKind::SEGMENT_STREAM, true});
    EXPECT_EQ(sim_j, (nlohmann::json{{"backend_kind", "SIMULATED"}, {"driver_family", "SIMULATED_DRIVE"}, {"execution_model", "CYCLIC_SETPOINT"}, {"hardware_validated", false}}));
    const auto ec_j = BuildBackendIdentityJson({ControllerBackendKind::ETHERCAT_CIA402, ExecutionModelKind::SEGMENT_STREAM, true});
    EXPECT_EQ(ec_j, (nlohmann::json{{"backend_kind", "ETHERCAT_CIA402"}, {"driver_family", "ETHERCAT_CIA402"}, {"execution_model", "CYCLIC_SETPOINT"}, {"hardware_validated", false}}));
    const auto smc_j = BuildBackendIdentityJson({ControllerBackendKind::SMC606_STREAM, ExecutionModelKind::CYCLIC_SETPOINT, true});
    EXPECT_EQ(smc_j, (nlohmann::json{{"backend_kind", "SMC606_STREAM"}, {"driver_family", "SMC606_IEC"}, {"execution_model", "SEGMENT_STREAM"}, {"hardware_validated", false}}));
    const auto unk_j = BuildBackendIdentityJson({static_cast<ControllerBackendKind>(99), static_cast<ExecutionModelKind>(77), true});
    EXPECT_EQ(unk_j, sim_j);

    // 4c. Null-input capabilities & non-object AugmentStatusWithBackendIdentity fail closed without throwing.
    const auto null_caps = BuildControllerCapabilitiesJson({});
    EXPECT_FALSE(null_caps["morphology"].value("configured", true));
    EXPECT_EQ(null_caps["morphology"].value("kinematics_family", ""), "UNCONFIGURED");
    EXPECT_FALSE(null_caps["process"].value("arc_welding", true));
    EXPECT_FALSE(null_caps["process"].value("laser_seam_tracking", true));
    EXPECT_FALSE(null_caps["backend"].value("cia402_sim_supervision_present", true));
    EXPECT_EQ(null_caps["control_authority"].value("current_user_role", ""), "OPERATOR");
    EXPECT_EQ(null_caps["control_authority"].value("operation_mode", ""), "MANUAL_T1");
    nlohmann::json non_obj = nlohmann::json::array({1, 2, 3});
    AugmentStatusWithBackendIdentity(non_obj, {ControllerBackendKind::SMC606_STREAM, ExecutionModelKind::SEGMENT_STREAM, true});
    EXPECT_TRUE(non_obj.is_array());
    EXPECT_EQ(non_obj.size(), 3u);

    // 5. Schema v1 negotiation mapping & malformed/leading-zero/overflow fail-closed fallback.
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.0"), "ipc/1.0");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.1"), "ipc/1.1");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.2"), "ipc/1.2");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.3"), "ipc/1.2");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.999999"), "ipc/1.2");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.00"), "ipc/1.0");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.01"), "ipc/1.1");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.02"), "ipc/1.2");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/01.2"), "ipc/1.2");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.1000000"), "ipc/1.0");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/0000001.2"), "ipc/1.0");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/2.0"), "ipc/1.0");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/0.2"), "ipc/1.0");
    EXPECT_STREQ(NegotiateSchemaV1Version(""), "ipc/1.0");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.2 "), "ipc/1.0");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.2.0"), "ipc/1.0");
    EXPECT_STREQ(NegotiateSchemaV1Version("ipc/1.-1"), "ipc/1.0");
    EXPECT_STREQ(NegotiateSchemaV1Version("invalid"), "ipc/1.0");
}

TEST(KabotIpcCapsU2Test, HelloV12NegotiationAndFourGroupCapabilitiesAcrossMorphologies) {
    InMemU2Harness h("morph_caps");

    // 1. Unconfigured baseline over ipc/1.0, ipc/1.1, ipc/1.2, and future ipc/1.3 (clamped to ipc/1.2).
    struct VerCase { const char* req; const char* exp; };
    for (const VerCase vc : {VerCase{"ipc/1.0", "ipc/1.0"}, VerCase{"ipc/1.1", "ipc/1.1"},
                             VerCase{"ipc/1.2", "ipc/1.2"}, VerCase{"ipc/1.3", "ipc/1.2"}, VerCase{"ipc/1.99", "ipc/1.2"}}) {
        const std::string raw_rep = h.disp.HandleRawRequest(MakeEnv(vc.req, "HELLO", h.ts));
        EXPECT_LE(raw_rep.size(), IpcDispatcher::kMaxMessageBytes);
        const auto rep = nlohmann::json::parse(raw_rep, nullptr, false);
        ASSERT_EQ(rep.value("type", ""), "HELLO_ACK") << vc.req;
        EXPECT_EQ(rep.value("schema_version", ""), vc.exp) << vc.req;
        const auto& p = rep["payload"];
        EXPECT_TRUE(p.value("ok", false));
        EXPECT_EQ(p.value("negotiated_version", ""), vc.exp);
        EXPECT_EQ(p.value("server_max_version", ""), "ipc/1.2");
        EXPECT_EQ(p.value("client_version", ""), vc.req);
        EXPECT_EQ(p["supported_schemas"], nlohmann::json::array({"ipc/1.0", "ipc/1.1", "ipc/1.2"}));
        ASSERT_TRUE(p.contains("capabilities") && p["capabilities"].is_object());
        const auto& caps = p["capabilities"];
        EXPECT_FALSE(caps["morphology"].value("configured", true));
        EXPECT_EQ(caps["morphology"].value("kinematics_family", ""), "UNCONFIGURED");
        EXPECT_EQ(caps["morphology"].value("arm_dof", -1), 0);
        EXPECT_FALSE(caps["process"].value("live_arc_execution_authorized", true));
        EXPECT_FALSE(caps["process"].value("laser_3d_processing", true));
        EXPECT_FALSE(caps["process"].value("laser_seam_tracking", true));
        EXPECT_TRUE(caps["process"].value("arc_welding", false));
        EXPECT_TRUE(caps["process"].value("staged_weld_job", false));
        EXPECT_TRUE(caps["process"].value("hybrid_burst_ir", false));
        EXPECT_TRUE(caps["process"].value("bounded_autonomy", false));
        EXPECT_EQ(caps["backend"].value("backend_kind", ""), "SIMULATED");
        EXPECT_EQ(caps["backend"].value("driver_family", ""), "SIMULATED_DRIVE");
        EXPECT_EQ(caps["backend"].value("execution_model", ""), "CYCLIC_SETPOINT");
        EXPECT_TRUE(caps["backend"].value("is_simulation", false));
        EXPECT_FALSE(caps["backend"].value("hardware_validated", true));
        EXPECT_TRUE(caps["backend"].value("cia402_sim_supervision_present", false));
        EXPECT_EQ(caps["control_authority"].value("role_model", ""), "DAEMON_GLOBAL_ROLE");
        EXPECT_EQ(caps["control_authority"].value("current_user_role", ""), "OPERATOR");
        EXPECT_FALSE(caps["control_authority"].value("exclusive_mastership_enforced", true));
        EXPECT_TRUE(caps["control_authority"].value("studio_allowlist_server_enforced", false));
        EXPECT_TRUE(caps["control_authority"].value("mastership_lease_supported", false));
        EXPECT_FALSE(caps["control_authority"].value("mastership_strict_mode", true));
        EXPECT_FALSE(caps["control_authority"].value("mastership_active", true));
        EXPECT_TRUE(caps["control_authority"].value("hardware_safety_owned", false));
        EXPECT_EQ(caps["control_authority"].value("operation_mode", ""), "MANUAL_T1");
    }

    // 2. Select 6R standard DH (allow_seam_offset=false) -> GET_CONTROLLER_CAPABILITIES reflects morphology truthfully.
    ASSERT_EQ(h.Call("ipc/1.2", "SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto c6 = h.Call("ipc/1.2", "GET_CONTROLLER_CAPABILITIES");
    ASSERT_EQ(c6.value("type", ""), "CONTROLLER_CAPABILITIES");
    EXPECT_EQ(c6.value("schema_version", ""), "ipc/1.2");
    EXPECT_EQ(c6["payload"].value("schema_max_version", ""), "ipc/1.2");
    const auto& m6 = c6["payload"]["capabilities"]["morphology"];
    EXPECT_TRUE(m6.value("configured", false));
    EXPECT_EQ(m6.value("active_model_id", ""), "robot_package_e2_valid");
    EXPECT_EQ(m6.value("kinematics_family", ""), "LEGACY_6R_DH");
    EXPECT_EQ(m6.value("arm_dof", -1), 6);
    EXPECT_EQ(m6.value("num_joints", -1), 6);
    EXPECT_EQ(m6.value("num_external_axes", -1), 0);
    EXPECT_EQ(m6.value("joint_kind_mask11", 999u), 0u);
    EXPECT_FALSE(m6.value("supports_5dof_plus_e1", true));
    EXPECT_FALSE(m6.value("supports_legacy_8dof_positioner_rpc", true));
    EXPECT_FALSE(c6["payload"]["capabilities"]["process"].value("laser_seam_tracking", true));
    EXPECT_FALSE(h.Call("ipc/1.2", "GET_SEAM_TRACKING_STATE")["payload"].value("allow_seam_offset", true));

    // 2b. Select pure 6R standard DH with allow_seam_offset=true -> laser_seam_tracking=true (matches GET_SEAM_TRACKING_STATE).
    ASSERT_EQ(h.Call("ipc/1.2", "SELECT_ROBOT_MODEL", {{"model_id", "legacy_6r_seam"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto c6s = h.Call("ipc/1.2", "GET_CONTROLLER_CAPABILITIES");
    ASSERT_EQ(c6s.value("type", ""), "CONTROLLER_CAPABILITIES");
    EXPECT_TRUE(c6s["payload"]["capabilities"]["process"].value("laser_seam_tracking", false));
    EXPECT_TRUE(h.Call("ipc/1.2", "GET_SEAM_TRACKING_STATE")["payload"].value("allow_seam_offset", false));

    // 3. Select synthetic 5-DOF+E1 (6 total joints, allow_seam_offset=true) -> supports_5dof_plus_e1=true, laser_seam_tracking=false.
    ASSERT_EQ(h.Call("ipc/1.2", "SELECT_ROBOT_MODEL", {{"model_id", "kabot_synth_5dof_e1"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto c5 = h.Call("ipc/1.2", "GET_CONTROLLER_CAPABILITIES");
    ASSERT_EQ(c5.value("type", ""), "CONTROLLER_CAPABILITIES");
    const auto& m5 = c5["payload"]["capabilities"]["morphology"];
    EXPECT_EQ(m5.value("kinematics_family", ""), "URDF_NDOF");
    EXPECT_EQ(m5.value("arm_dof", -1), 5);
    EXPECT_EQ(m5.value("num_joints", -1), 6);
    EXPECT_EQ(m5.value("num_external_axes", -1), 1);
    EXPECT_EQ(m5.value("joint_kind_mask11", 999u), 0x07u);
    EXPECT_TRUE(m5.value("supports_5dof_plus_e1", false));
    EXPECT_FALSE(m5.value("supports_legacy_8dof_positioner_rpc", true));
    EXPECT_FALSE(c5["payload"]["capabilities"]["process"].value("laser_seam_tracking", true));
    EXPECT_FALSE(h.Call("ipc/1.2", "GET_SEAM_TRACKING_STATE")["payload"].value("allow_seam_offset", true));

    // 4. Select legacy 6R+2 (8-DOF) with allow_seam_offset=true -> supports_legacy_8dof_positioner_rpc=true, laser_seam_tracking=false (ext!=0).
    ASSERT_EQ(h.Call("ipc/1.2", "SELECT_ROBOT_MODEL", {{"model_id", "legacy_6r_pos2_seam"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto c8 = h.Call("ipc/1.2", "GET_CONTROLLER_CAPABILITIES");
    ASSERT_EQ(c8.value("type", ""), "CONTROLLER_CAPABILITIES");
    const auto& m8 = c8["payload"]["capabilities"]["morphology"];
    EXPECT_EQ(m8.value("kinematics_family", ""), "LEGACY_6R_DH");
    EXPECT_EQ(m8.value("arm_dof", -1), 6);
    EXPECT_EQ(m8.value("num_joints", -1), 8);
    EXPECT_EQ(m8.value("num_external_axes", -1), 2);
    EXPECT_FALSE(m8.value("supports_5dof_plus_e1", true));
    EXPECT_TRUE(m8.value("supports_legacy_8dof_positioner_rpc", false));
    EXPECT_FALSE(c8["payload"]["capabilities"]["process"].value("laser_seam_tracking", true));
    EXPECT_FALSE(h.Call("ipc/1.2", "GET_SEAM_TRACKING_STATE")["payload"].value("allow_seam_offset", true));

    // 4b. GET_CONTROLLER_CAPABILITIES honors v1 schema negotiation across ipc/1.0, ipc/1.1, ipc/1.2, ipc/1.3 and rejects ipc/2.0.
    for (const VerCase vc : {VerCase{"ipc/1.0", "ipc/1.0"}, VerCase{"ipc/1.1", "ipc/1.1"},
                             VerCase{"ipc/1.2", "ipc/1.2"}, VerCase{"ipc/1.3", "ipc/1.2"}}) {
        const auto gc = h.Call(vc.req, "GET_CONTROLLER_CAPABILITIES");
        ASSERT_EQ(gc.value("type", ""), "CONTROLLER_CAPABILITIES") << vc.req;
        EXPECT_EQ(gc.value("schema_version", ""), vc.exp) << vc.req;
        EXPECT_EQ(gc["payload"].value("schema_max_version", ""), "ipc/1.2");
    }
    const auto gc20 = h.Call("ipc/2.0", "GET_CONTROLLER_CAPABILITIES");
    ASSERT_EQ(gc20.value("type", ""), "ERROR");
    EXPECT_EQ(gc20["payload"].value("error_code", ""), "UNSUPPORTED_SCHEMA_VERSION");

    // 4c. Direct builder fail-closed checks: empty active_model_id -> unconfigured; null cell_ctx -> 8-DOF positioner RPC false.
    const auto empty_mid = BuildControllerCapabilitiesJson({&h.runner, &h.weld, &h.ctx, "", {}});
    EXPECT_FALSE(empty_mid["morphology"].value("configured", true));
    EXPECT_EQ(empty_mid["morphology"].value("kinematics_family", ""), "UNCONFIGURED");
    const auto no_ctx = BuildControllerCapabilitiesJson({&h.runner, &h.weld, nullptr, "legacy_6r_pos2_seam", {}});
    EXPECT_TRUE(no_ctx["morphology"].value("configured", false));
    EXPECT_FALSE(no_ctx["morphology"].value("supports_legacy_8dof_positioner_rpc", true));
    EXPECT_FALSE(no_ctx["process"].value("laser_seam_tracking", true));

    // 5. Select 9-DOF URDF workcell -> URDF_NDOF, 6 arm + 3 ext, legacy 8-DOF RPC false.
    ASSERT_EQ(h.Call("ipc/1.2", "SELECT_ROBOT_MODEL", {{"model_id", "ndof_workcell_6r_track_pos_9dof"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto c9 = h.Call("ipc/1.2", "GET_CONTROLLER_CAPABILITIES");
    ASSERT_EQ(c9.value("type", ""), "CONTROLLER_CAPABILITIES");
    const auto& m9 = c9["payload"]["capabilities"]["morphology"];
    EXPECT_EQ(m9.value("kinematics_family", ""), "URDF_NDOF");
    EXPECT_EQ(m9.value("arm_dof", -1), 6);
    EXPECT_EQ(m9.value("num_joints", -1), 9);
    EXPECT_EQ(m9.value("num_external_axes", -1), 3);
    EXPECT_FALSE(m9.value("supports_5dof_plus_e1", true));
    EXPECT_FALSE(m9.value("supports_legacy_8dof_positioner_rpc", true));
}

TEST(KabotIpcCapsU2Test, BackendIdentityDecoupledFromCia402SimAndLiveAuthorityState) {
    InMemU2Harness h("backend_decouple");
    ASSERT_EQ(h.Call("ipc/1.2", "SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(h.Call("ipc/1.2", "START_HOMING").value("type", ""), "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);

    // Arm and fault simulated CiA-402 supervision -> GET_STATUS & capabilities MUST still report SIMULATED / hardware_validated=false!
    ASSERT_EQ(h.Call("ipc/1.2", "STEP_CIA402_DRIVE_STATE", {
        {"controlword_0x6040", 0x0006u}, {"dc_bus_ready", true}, {"arm_supervision", true}, {"sim_hw_fault_pin", true}
    }).value("type", ""), "CIA402_DRIVE_STEPPED");

    const auto w8 = h.Call("ipc/1.2", "GET_WAVE8_CELL_OPS_STATE");
    ASSERT_EQ(w8.value("type", ""), "WAVE8_CELL_OPS_STATE");
    EXPECT_TRUE(w8["payload"].value("cia402_armed", false));
    EXPECT_TRUE(w8["payload"].value("cia402_fault_latched", false));

    const auto st = h.Call("ipc/1.2", "GET_STATUS");
    ASSERT_EQ(st.value("type", ""), "STATUS");
    EXPECT_EQ(st["payload"].value("backend_kind", ""), "SIMULATED");
    EXPECT_EQ(st["payload"].value("driver_family", ""), "SIMULATED_DRIVE");
    EXPECT_EQ(st["payload"].value("execution_model", ""), "CYCLIC_SETPOINT");
    EXPECT_FALSE(st["payload"].value("hardware_validated", true));

    const auto caps_rep = h.Call("ipc/1.2", "GET_CONTROLLER_CAPABILITIES");
    ASSERT_EQ(caps_rep.value("type", ""), "CONTROLLER_CAPABILITIES");
    const auto& be = caps_rep["payload"]["capabilities"]["backend"];
    EXPECT_EQ(be.value("backend_kind", ""), "SIMULATED");
    EXPECT_EQ(be.value("driver_family", ""), "SIMULATED_DRIVE");
    EXPECT_EQ(be.value("execution_model", ""), "CYCLIC_SETPOINT");
    EXPECT_TRUE(be.value("is_simulation", false));
    EXPECT_FALSE(be.value("hardware_validated", true));
    EXPECT_TRUE(be.value("cia402_sim_supervision_present", false));

    // Explicit non-default backend descriptors (ETHERCAT_CIA402 & SMC606_STREAM) reflect truthfully in BOTH GET_STATUS & GET_CONTROLLER_CAPABILITIES.
    h.disp.SetBackendDescriptor({ControllerBackendKind::ETHERCAT_CIA402, ExecutionModelKind::SEGMENT_STREAM, true});
    const auto st_ec = h.Call("ipc/1.2", "GET_STATUS");
    ASSERT_EQ(st_ec.value("type", ""), "STATUS");
    EXPECT_EQ(st_ec["payload"].value("backend_kind", ""), "ETHERCAT_CIA402");
    EXPECT_EQ(st_ec["payload"].value("driver_family", ""), "ETHERCAT_CIA402");
    EXPECT_EQ(st_ec["payload"].value("execution_model", ""), "CYCLIC_SETPOINT");
    EXPECT_FALSE(st_ec["payload"].value("hardware_validated", true));
    const auto caps_ec = h.Call("ipc/1.2", "GET_CONTROLLER_CAPABILITIES");
    ASSERT_EQ(caps_ec.value("type", ""), "CONTROLLER_CAPABILITIES");
    EXPECT_EQ(caps_ec["payload"]["capabilities"]["backend"].value("backend_kind", ""), "ETHERCAT_CIA402");
    EXPECT_EQ(caps_ec["payload"]["capabilities"]["backend"].value("execution_model", ""), "CYCLIC_SETPOINT");
    EXPECT_FALSE(caps_ec["payload"]["capabilities"]["backend"].value("is_simulation", true));
    EXPECT_FALSE(caps_ec["payload"]["capabilities"]["backend"].value("hardware_validated", true));
    EXPECT_TRUE(caps_ec["payload"]["capabilities"]["backend"].value("cia402_sim_supervision_present", false));

    h.disp.SetBackendDescriptor({ControllerBackendKind::SMC606_STREAM, ExecutionModelKind::CYCLIC_SETPOINT, true});
    const auto st_smc = h.Call("ipc/1.2", "GET_STATUS");
    ASSERT_EQ(st_smc.value("type", ""), "STATUS");
    EXPECT_EQ(st_smc["payload"].value("backend_kind", ""), "SMC606_STREAM");
    EXPECT_EQ(st_smc["payload"].value("driver_family", ""), "SMC606_IEC");
    EXPECT_EQ(st_smc["payload"].value("execution_model", ""), "SEGMENT_STREAM");
    EXPECT_FALSE(st_smc["payload"].value("hardware_validated", true));
    const auto caps_smc = h.Call("ipc/1.2", "GET_CONTROLLER_CAPABILITIES");
    ASSERT_EQ(caps_smc.value("type", ""), "CONTROLLER_CAPABILITIES");
    EXPECT_EQ(caps_smc["payload"]["capabilities"]["backend"].value("backend_kind", ""), "SMC606_STREAM");
    EXPECT_EQ(caps_smc["payload"]["capabilities"]["backend"].value("driver_family", ""), "SMC606_IEC");
    EXPECT_EQ(caps_smc["payload"]["capabilities"]["backend"].value("execution_model", ""), "SEGMENT_STREAM");
    EXPECT_FALSE(caps_smc["payload"]["capabilities"]["backend"].value("is_simulation", true));
    EXPECT_FALSE(caps_smc["payload"]["capabilities"]["backend"].value("hardware_validated", true));

    // Role & operation mode transitions are reflected truthfully in control_authority without claiming mastership.
    ASSERT_EQ(h.Call("ipc/1.2", "AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}).value("type", ""), "USER_ROLE_SWITCHED");
    ASSERT_EQ(h.Call("ipc/1.2", "SET_OPERATION_MODE", {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const auto caps_auth = h.Call("ipc/1.2", "GET_CONTROLLER_CAPABILITIES");
    ASSERT_EQ(caps_auth.value("type", ""), "CONTROLLER_CAPABILITIES");
    const auto& ca = caps_auth["payload"]["capabilities"]["control_authority"];
    EXPECT_EQ(ca.value("current_user_role", ""), "EXPERT");
    EXPECT_EQ(ca.value("operation_mode", ""), "AUTO");
    EXPECT_FALSE(ca.value("exclusive_mastership_enforced", true));
    EXPECT_TRUE(ca.value("studio_allowlist_server_enforced", false));
    EXPECT_TRUE(ca.value("mastership_lease_supported", false));
    EXPECT_FALSE(ca.value("mastership_active", true));
    EXPECT_TRUE(ca.value("hardware_safety_owned", false));

    // MAJOR-1 regression: PositionerRtcpCoordinator-intercepted GET_STATUS (armed RTCP job) MUST preserve all 4 backend identity fields.
    InMemU2Harness hr("rtcp_status");
    ASSERT_EQ(hr.Call("ipc/1.2", "SELECT_ROBOT_MODEL", {{"model_id", "legacy_6r_pos2_seam"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(hr.Call("ipc/1.2", "START_HOMING").value("type", ""), "HOMING_STATE");
    ASSERT_EQ(hr.runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    ASSERT_EQ(hr.Call("ipc/1.2", "SET_WELD_RECIPE", {{"recipe_id", "mig_u2"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 35.0}}).value("type", ""), "WELD_RECIPE_ACK");
    const auto plan_rep = hr.Call("ipc/1.2", "PLAN_RTCP_WELD_JOB", {{"job_id", "rtcp_u2_cap_check"}, {"seam_points_wp_mm", {{-12.0, 0.0, 25.0}, {12.0, 0.0, 25.0}}}, {"seam_normal_wp", {0.0, 0.0, 1.0}}});
    ASSERT_EQ(plan_rep.value("type", ""), "RTCP_WELD_JOB_PLANNED") << plan_rep.dump();
    const auto st_rtcp_sim = hr.Call("ipc/1.2", "GET_STATUS");
    ASSERT_EQ(st_rtcp_sim.value("type", ""), "STATUS");
    EXPECT_EQ(st_rtcp_sim["payload"].value("job_state", ""), "PREFLIGHT_OK");
    EXPECT_EQ(st_rtcp_sim["payload"].value("job_id", ""), "rtcp_u2_cap_check");
    EXPECT_EQ(st_rtcp_sim["payload"].value("backend_kind", ""), "SIMULATED");
    EXPECT_EQ(st_rtcp_sim["payload"].value("driver_family", ""), "SIMULATED_DRIVE");
    EXPECT_EQ(st_rtcp_sim["payload"].value("execution_model", ""), "CYCLIC_SETPOINT");
    EXPECT_FALSE(st_rtcp_sim["payload"].value("hardware_validated", true));
    hr.disp.SetBackendDescriptor({ControllerBackendKind::SMC606_STREAM, ExecutionModelKind::CYCLIC_SETPOINT, true});
    const auto st_rtcp_smc = hr.Call("ipc/1.2", "GET_STATUS");
    ASSERT_EQ(st_rtcp_smc.value("type", ""), "STATUS");
    EXPECT_EQ(st_rtcp_smc["payload"].value("job_id", ""), "rtcp_u2_cap_check");
    EXPECT_EQ(st_rtcp_smc["payload"].value("backend_kind", ""), "SMC606_STREAM");
    EXPECT_EQ(st_rtcp_smc["payload"].value("driver_family", ""), "SMC606_IEC");
    EXPECT_EQ(st_rtcp_smc["payload"].value("execution_model", ""), "SEGMENT_STREAM");
    EXPECT_FALSE(st_rtcp_smc["payload"].value("hardware_validated", true));
}

TEST(KabotIpcCapsU2Test, LiveZmqDaemonHelloV12GetCapabilitiesAndStatusBackendParity) {
    const auto base = MakeScratch("zmq_u2");
    ASSERT_NO_FATAL_FAILURE(CopyFixturesAndSynthesizeVariants(base / "pkgs"));

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = base / "pkgs";
    cfg.jobs_dir = base / "jobs";
    cfg.tools_dir = base / "tools";
    cfg.data_root = base / "data";
    cfg.sim_pin_dir = base / "pins";
    cfg.initial_model_id = "kabot_synth_5dof_e1";
    cfg.session_id = "sess_kabot_caps_u2";
    cfg.operator_id = "op_u2";
    cfg.cycle_sleep_us = 200u;
    cfg.pub_heartbeat_cycles = 5u;
    cfg.pub_joint_telemetry_cycles = 5u;
    cfg.max_runtime_ms = 60000ULL;
    cfg.disk_probe_fn = [](const std::filesystem::path&) noexcept -> dataplane::DiskSpaceSample {
        return {1000000000ULL, 500000000ULL, true};
    };

    ControllerDaemonHost host(std::move(cfg));
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::context_t zctx(1);
    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.set(zmq::sockopt::sndtimeo, 3000);
    req.connect(host.BoundRepEndpoint());

    zmq::socket_t sub(zctx, zmq::socket_type::sub);
    sub.set(zmq::sockopt::linger, 0);
    sub.set(zmq::sockopt::rcvtimeo, 2500);
    sub.set(zmq::sockopt::subscribe, "");
    sub.connect(host.BoundPubEndpoint());

    int64_t ts = 100;
    // Legacy v0.1.4 HMI client sends ipc/1.1 HELLO -> receives ipc/1.1 negotiated_version + server_max_version="ipc/1.2".
    const auto h11 = SendZmq(req, MakeEnv("ipc/1.1", "HELLO", ts));
    ASSERT_EQ(h11.value("type", ""), "HELLO_ACK");
    EXPECT_EQ(h11.value("schema_version", ""), "ipc/1.1");
    EXPECT_EQ(h11["payload"].value("negotiated_version", ""), "ipc/1.1");
    EXPECT_EQ(h11["payload"].value("server_max_version", ""), "ipc/1.2");
    EXPECT_EQ(h11["payload"]["supported_schemas"], nlohmann::json::array({"ipc/1.0", "ipc/1.1", "ipc/1.2"}));

    // ipc/1.2 client negotiates ipc/1.2 and observes 5-DOF+E1 capabilities directly in HELLO_ACK & GET_CONTROLLER_CAPABILITIES.
    const auto h12 = SendZmq(req, MakeEnv("ipc/1.2", "HELLO", ts));
    ASSERT_EQ(h12.value("type", ""), "HELLO_ACK");
    EXPECT_EQ(h12.value("schema_version", ""), "ipc/1.2");
    EXPECT_EQ(h12["payload"].value("negotiated_version", ""), "ipc/1.2");
    const auto gcaps = SendZmq(req, MakeEnv("ipc/1.2", "GET_CONTROLLER_CAPABILITIES", ts));
    ASSERT_EQ(gcaps.value("type", ""), "CONTROLLER_CAPABILITIES");
    EXPECT_EQ(gcaps["payload"]["capabilities"], h12["payload"]["capabilities"]);
    EXPECT_TRUE(gcaps["payload"]["capabilities"]["morphology"].value("supports_5dof_plus_e1", false));
    EXPECT_EQ(gcaps["payload"]["capabilities"]["backend"].value("backend_kind", ""), "SIMULATED");
    EXPECT_FALSE(gcaps["payload"]["capabilities"]["backend"].value("hardware_validated", true));

    // GET_STATUS carries matching flat backend fields.
    const auto st = SendZmq(req, MakeEnv("ipc/1.2", "GET_STATUS", ts));
    ASSERT_EQ(st.value("type", ""), "STATUS");
    EXPECT_EQ(st["payload"].value("backend_kind", ""), "SIMULATED");
    EXPECT_EQ(st["payload"].value("driver_family", ""), "SIMULATED_DRIVE");
    EXPECT_EQ(st["payload"].value("execution_model", ""), "CYCLIC_SETPOINT");
    EXPECT_FALSE(st["payload"].value("hardware_validated", true));

    // Live PUB parity: STATUS keeps schema_version="ipc/1.0" + 4 flat backend fields; JOINT_TELEMETRY keeps "ipc/1.1".
    bool saw_pub_status = false, saw_pub_jt = false;
    for (int i = 0; i < 64 && (!saw_pub_status || !saw_pub_jt); ++i) {
        zmq::message_t msg;
        if (!sub.recv(msg, zmq::recv_flags::none).has_value()) break;
        const auto env = nlohmann::json::parse(msg.to_string(), nullptr, false);
        if (!env.is_object()) continue;
        if (!saw_pub_status && env.value("type", "") == "STATUS") {
            saw_pub_status = true;
            EXPECT_EQ(env.value("schema_version", ""), "ipc/1.0");
            EXPECT_EQ(env["payload"].value("backend_kind", ""), "SIMULATED");
            EXPECT_EQ(env["payload"].value("driver_family", ""), "SIMULATED_DRIVE");
            EXPECT_EQ(env["payload"].value("execution_model", ""), "CYCLIC_SETPOINT");
            EXPECT_FALSE(env["payload"].value("hardware_validated", true));
        } else if (!saw_pub_jt && env.value("type", "") == "JOINT_TELEMETRY") {
            saw_pub_jt = true;
            EXPECT_EQ(env.value("schema_version", ""), "ipc/1.1");
        }
    }
    EXPECT_TRUE(saw_pub_status);
    EXPECT_TRUE(saw_pub_jt);

    sub.close();
    req.close();
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    std::error_code ec;
    std::filesystem::remove_all(base, ec);
}
}  // namespace
