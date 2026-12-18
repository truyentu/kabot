#include <gtest/gtest.h>
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include <nlohmann/json.hpp>
#include <array>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller;
using namespace robotcontroller::ipc;

std::atomic<uint64_t> g_auth_test_id{1ULL};

std::filesystem::path MakeScratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("b21_auth_" + std::string(tag) + "_" + std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_auth_test_id.fetch_add(1ULL)));
    for (const char* sub : {"jobs", "tools"}) std::filesystem::create_directories(d / sub);
    return d;
}

std::string MakeEnv11(const std::string& type, int64_t& ts, nlohmann::json pl = nlohmann::json::object()) {
    ++ts;
    return nlohmann::json{{"schema_version", "ipc/1.1"}, {"type", type},
                          {"correlation_id", "auth-" + std::to_string(ts)}, {"ts_ms", ts},
                          {"payload", std::move(pl)}}.dump();
}

void WriteBytes(const std::filesystem::path& p, const std::string& data) {
    std::filesystem::create_directories(p.parent_path());
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(out.is_open());
    out.write(data.data(), static_cast<std::streamsize>(data.size()));
    ASSERT_TRUE(out.good());
}

nlohmann::json MakeValidRoleEntry(const std::string& passcode, const std::string& salt_hex, uint32_t iters) {
    std::array<uint8_t, 64> salt{};
    std::size_t slen = 0u;
    EXPECT_TRUE(RoleAuthStore::HexDecode(salt_hex, salt.data(), salt.size(), slen));
    std::array<uint8_t, 32> dk{};
    EXPECT_TRUE(RoleAuthStore::DerivePbkdf2HmacSha256(
        reinterpret_cast<const uint8_t*>(passcode.data()), passcode.size(),
        salt.data(), slen, iters, dk));
    return nlohmann::json{
        {"algorithm", RoleAuthStore::kAlgorithmName},
        {"iterations", iters},
        {"salt_hex", salt_hex},
        {"hash_hex", RoleAuthStore::HexEncode(dk.data(), dk.size())},
    };
}

nlohmann::json MakeValidConfigJson(const std::string& exp_pw, const std::string& adm_pw,
                                   uint32_t iters = RoleAuthStore::kMinIterations,
                                   const std::string& exp_salt = "00112233445566778899aabbccddeeff",
                                   const std::string& adm_salt = "ffeeddccbbaa99887766554433221100") {
    return nlohmann::json{
        {"schema_version", RoleAuthStore::kConfigSchemaVersion},
        {"require_configured_auth", true},
        {"roles", {
            {"EXPERT", MakeValidRoleEntry(exp_pw, exp_salt, iters)},
            {"ADMIN", MakeValidRoleEntry(adm_pw, adm_salt, iters)},
        }},
    };
}

struct ScopedStrictEnv {
    bool had_prev = false;
    std::string prev_val;

    explicit ScopedStrictEnv(const char* new_val) {
#ifdef _WIN32
        char* buf = nullptr;
        std::size_t len = 0u;
        if (_dupenv_s(&buf, &len, RoleAuthStore::kStrictEnvVar) == 0 && buf != nullptr) {
            had_prev = true;
            prev_val = buf;
            std::free(buf);
        }
        _putenv_s(RoleAuthStore::kStrictEnvVar, new_val ? new_val : "");
#else
        if (const char* cur = std::getenv(RoleAuthStore::kStrictEnvVar); cur != nullptr) {
            had_prev = true;
            prev_val = cur;
        }
        if (new_val != nullptr) setenv(RoleAuthStore::kStrictEnvVar, new_val, 1);
        else unsetenv(RoleAuthStore::kStrictEnvVar);
#endif
    }

    ~ScopedStrictEnv() {
#ifdef _WIN32
        _putenv_s(RoleAuthStore::kStrictEnvVar, had_prev ? prev_val.c_str() : "");
#else
        if (had_prev) setenv(RoleAuthStore::kStrictEnvVar, prev_val.c_str(), 1);
        else unsetenv(RoleAuthStore::kStrictEnvVar);
#endif
    }
};

struct AuthIpcHarness {
    std::filesystem::path base;
    jobs::SimulatedFeedbackPort fb{};
    welding::SimulatedWeldProcessPort wp{};
    jobs::MotionSimRunner runner{fb};
    jobs::JobManager jobs{runner};
    IpcWorkspaceConfig ws;
    WeldWorkflowCoordinator weld;
    CellSharedContext ctx;
    IpcDispatcher disp;
    int64_t ts = 1;

    explicit AuthIpcHarness(const char* tag)
        : base(MakeScratch(tag)),
          ws{ROBOTCONTROLLER_FIXTURE_DIR, base / "jobs", base / "tools"},
          weld(runner, jobs, wp, ws, nullptr),
          ctx(runner, jobs, &weld, ws, "", nullptr, 150u, nullptr, "", true, &wp),
          disp(runner, jobs, ws, nullptr) {
        wp.SetGasPressureOk(true);
        disp.SetWeldCoordinator(&weld);
        disp.SetCellContext(&ctx);
    }

    nlohmann::json Call11(const std::string& type, nlohmann::json pl = nlohmann::json::object()) {
        return nlohmann::json::parse(disp.HandleRawRequest(MakeEnv11(type, ts, std::move(pl))), nullptr, false);
    }
    nlohmann::json Call10(const std::string& type, nlohmann::json pl = nlohmann::json::object()) {
        ++ts;
        const std::string raw = nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type},
            {"correlation_id", "auth10-" + std::to_string(ts)}, {"ts_ms", ts}, {"payload", std::move(pl)}}.dump();
        return nlohmann::json::parse(disp.HandleRawRequest(raw), nullptr, false);
    }
};

}  // namespace

TEST(RoleAuthSaltedR2Test, Pbkdf2HmacSha256MatchesRfcAndPythonReferenceVectors) {
    struct Vec {
        std::string pw;
        std::string salt;
        uint32_t iters;
        const char* expected_hex;
    };
    const std::vector<Vec> vectors{
        {"password", "salt", 1u, "120fb6cffcf8b32c43e7225256c4f837a86548c92ccc35480805987cb70be17b"},
        {"password", "salt", 2u, "ae4d0c95af6b46d32d0adff928f06dd02a303f8ef3c251dfd6e2d85a95474c43"},
        {"password", "salt", 4096u, "c5e478d59288c841aa530db6845c4c8d962893a001ce4e11a4963873aa98134a"},
        {"passwordPASSWORDpassword", "saltSALTsaltSALTsaltSALTsaltSALTsalt", 4096u,
         "348c89dbcbd32b2f32d814b8116e84cf2b17347ebc1800181c4e2a1fb8dd53e1"},
        {std::string(80u, 'A'), std::string(20u, 'B'), 1000u,
         "6e4087322ac24d036ba9459c10ebb5b0c61e15ff5853baa16b7b43f40d0a8d06"},
        {std::string("pass\0word", 9u), std::string("sa\0lt", 5u), 4096u,
         "89b69d0516f829893c696226650a86878c029ac13ee276509d5ae58b6466a724"},
        // SHA-256 block & padding boundaries: key 64/65/119/120/128, salt+blk_idx 55/56/64/68/4
        {std::string(64u, 'p'), std::string(51u, 's'), 2u,
         "d3abfa5fcfeacd1e393dbe47944052e156fd20c9a853f5fb3ab78dda1001a317"},
        {std::string(65u, 'p'), std::string(52u, 's'), 2u,
         "6078a787134b1b7fa9c3efdba658a11d30685d2a5c3c297d73d2257be792d847"},
        {std::string(119u, 'p'), std::string(60u, 's'), 2u,
         "770a7dc71aeb2c9efc36dc47770da7a5473a339893063728d93701d361d2422b"},
        {std::string(120u, 'p'), std::string(64u, 's'), 2u,
         "cf85d402ed7fac301dce3b7320686d19b9ec01dcb665e4b06dde6b5398a6a87e"},
        {std::string(128u, 'p'), std::string{}, 2u,
         "aafe5df03e8c226493ffa7d854ef2572e9ae30a559e761a2c59bb7e42b3c7732"},
    };
    for (const auto& v : vectors) {
        std::array<uint8_t, 32> dk{};
        ASSERT_TRUE(RoleAuthStore::DerivePbkdf2HmacSha256(
            reinterpret_cast<const uint8_t*>(v.pw.data()), v.pw.size(),
            reinterpret_cast<const uint8_t*>(v.salt.data()), v.salt.size(), v.iters, dk));
        EXPECT_EQ(RoleAuthStore::HexEncode(dk.data(), dk.size()), v.expected_hex);
    }

    std::array<uint8_t, 32> bad{};
    EXPECT_FALSE(RoleAuthStore::DerivePbkdf2HmacSha256(nullptr, 4u, nullptr, 0u, 1u, bad));
    EXPECT_FALSE(RoleAuthStore::DerivePbkdf2HmacSha256(nullptr, 0u, nullptr, 4u, 1u, bad));
    EXPECT_FALSE(RoleAuthStore::DerivePbkdf2HmacSha256(nullptr, 0u, nullptr, 0u, 0u, bad));

    std::array<uint8_t, 32> a{}, b{};
    a.fill(0x5Au);
    b.fill(0x5Au);
    EXPECT_TRUE(RoleAuthStore::ConstantTimeEquals32(a, b));
    b[31] ^= 0x01u;
    EXPECT_FALSE(RoleAuthStore::ConstantTimeEquals32(a, b));

    std::string secret = "top_secret_pw";
    RoleAuthStore::WipeString(secret);
    EXPECT_TRUE(secret.empty());
}

TEST(RoleAuthSaltedR2Test, PolicyASimDefaultFallbackAndStrictModeFailClosed) {
    AuthIpcHarness h("policy_a");
    ASSERT_NE(h.ctx.NabotWeldMod(), nullptr);

    // Unset strict env also permits Policy A fallback.
    {
        ScopedStrictEnv env_unset(nullptr);
        const auto ok_unset = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", std::string("kuka") + "_expert"}});
        ASSERT_EQ(ok_unset["type"], "USER_ROLE_SWITCHED");
        EXPECT_EQ(ok_unset["payload"]["auth_source"], "sim_default");
        ASSERT_EQ(h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "OPERATOR"}})["type"], "USER_ROLE_SWITCHED");
    }

    // Clear strict env ("0") for Policy A baseline verification.
    {
        ScopedStrictEnv env_off("0");
        const auto bad = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "wrong_pw"}});
        EXPECT_EQ(bad["type"], "ERROR");
        EXPECT_EQ(bad["payload"]["error_code"], "MODE_FORBIDDEN");
        EXPECT_EQ(bad["payload"]["detail"], "invalid_role_credentials");
        EXPECT_EQ(bad.dump().find("wrong_pw"), std::string::npos);

        const auto empty_pw = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", ""}});
        EXPECT_EQ(empty_pw["payload"]["error_code"], "MODE_FORBIDDEN");

        const auto huge_pw = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", std::string(300u, 'x')}});
        EXPECT_EQ(huge_pw["payload"]["error_code"], "MODE_FORBIDDEN");

        const auto nul_pw = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", std::string("a\0b", 3u)}});
        EXPECT_EQ(nul_pw["payload"]["error_code"], "MODE_FORBIDDEN");

        // Sim-default credentials accepted via salted PBKDF2 digest when auth_roles.json is absent.
        const std::string sim_exp = std::string("kuka") + "_expert";
        const std::string sim_adm = std::string("kuka") + "_admin";
        const auto ok_e = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", sim_exp}});
        ASSERT_EQ(ok_e["type"], "USER_ROLE_SWITCHED");
        EXPECT_EQ(ok_e["payload"]["user_role"], "EXPERT");
        EXPECT_EQ(ok_e["payload"]["auth_source"], "sim_default");

        const auto ok_a = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", sim_adm}});
        ASSERT_EQ(ok_a["type"], "USER_ROLE_SWITCHED");
        EXPECT_EQ(ok_a["payload"]["user_role"], "ADMIN");
        EXPECT_EQ(ok_a["payload"]["auth_source"], "sim_default");

        const auto ok_op = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "OPERATOR"}});
        ASSERT_EQ(ok_op["type"], "USER_ROLE_SWITCHED");
        EXPECT_EQ(ok_op["payload"]["user_role"], "OPERATOR");
        EXPECT_EQ(ok_op["payload"]["auth_source"], "none");

        // Programmatic strict mode blocks missing config fail-closed.
        h.ctx.NabotWeldMod()->AuthStore().SetRequireConfiguredAuth(true);
        const auto req_api = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", sim_exp}});
        EXPECT_EQ(req_api["type"], "ERROR");
        EXPECT_EQ(req_api["payload"]["error_code"], "PREFLIGHT_FAILED");
        EXPECT_EQ(req_api["payload"]["detail"], "auth_config_required");
        EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR);
        h.ctx.NabotWeldMod()->AuthStore().SetRequireConfiguredAuth(false);
    }

    // Strict mode via environment variable GRC_REQUIRE_AUTH_CONFIG=1 and non-"0" values fail-closed.
    for (const char* v : {"1", "true", "yes"}) {
        ScopedStrictEnv env_on(v);
        const auto rep = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", std::string("kuka") + "_admin"}});
        EXPECT_EQ(rep["type"], "ERROR") << v;
        EXPECT_EQ(rep["payload"]["error_code"], "PREFLIGHT_FAILED") << v;
        EXPECT_EQ(rep["payload"]["detail"], "auth_config_required") << v;
    }
}

TEST(RoleAuthSaltedR2Test, ConfiguredAuthRolesJsonOverridesSimDefaultAndSupportsLiveRotationAndBackupRestore) {
    AuthIpcHarness h("configured");
    ScopedStrictEnv env_on("1");  // Must succeed even under strict mode once valid auth_roles.json exists.

    const auto cfg_path = h.ws.tools_dir / RoleAuthStore::kConfigSubdir / RoleAuthStore::kConfigFileName;
    WriteBytes(cfg_path, MakeValidConfigJson("Factory#Expert!2026", "Factory#Admin!2026", 100000u).dump(2));

    // Old sim-default credentials MUST be rejected once auth_roles.json exists.
    const auto old_exp = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", std::string("kuka") + "_expert"}});
    EXPECT_EQ(old_exp["type"], "ERROR");
    EXPECT_EQ(old_exp["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(old_exp["payload"]["detail"], "invalid_role_credentials");
    EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR);

    // Configured EXPERT succeeds, coexists cleanly with ToolCatalogRegistry (GET_TOOL_LIST) and unlocks RESTORE_CONTROLLER_BACKUP.
    ASSERT_EQ(h.Call10("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(h.Call10("GET_TOOL_LIST")["type"], "TOOL_LIST");
    const auto bk = h.Call11("CREATE_CONTROLLER_BACKUP", {{"backup_id", "bk_auth_01"}});
    ASSERT_EQ(bk["type"], "CONTROLLER_BACKUP_CREATED");
    EXPECT_EQ(h.Call11("RESTORE_CONTROLLER_BACKUP", {{"backup_id", "bk_auth_01"}})["payload"]["error_code"], "MODE_FORBIDDEN");

    const auto exp_ok = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "Factory#Expert!2026"}});
    ASSERT_EQ(exp_ok["type"], "USER_ROLE_SWITCHED");
    EXPECT_EQ(exp_ok["payload"]["user_role"], "EXPERT");
    EXPECT_EQ(exp_ok["payload"]["auth_source"], "configured");

    const auto rst = h.Call11("RESTORE_CONTROLLER_BACKUP", {{"backup_id", "bk_auth_01"}});
    ASSERT_EQ(rst["type"], "CONTROLLER_BACKUP_RESTORED");

    // Failed ADMIN escalation preserves current EXPERT role (no clobber).
    const auto adm_bad = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", "wrong_admin"}});
    EXPECT_EQ(adm_bad["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::EXPERT);

    // Live credential rotation on disk takes effect immediately without restart.
    WriteBytes(cfg_path, MakeValidConfigJson("Rotated#Exp!2", "Rotated#Adm!2", 120000u,
                                             "102030405060708090a0b0c0d0e0f00112233445566778899aabbccddeeff001",
                                             "0102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f20").dump(2));
    EXPECT_EQ(h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", "Factory#Admin!2026"}})["payload"]["error_code"], "MODE_FORBIDDEN");
    const auto adm_rot = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "ADMIN"}, {"passcode", "Rotated#Adm!2"}});
    ASSERT_EQ(adm_rot["type"], "USER_ROLE_SWITCHED");
    EXPECT_EQ(adm_rot["payload"]["user_role"], "ADMIN");
    EXPECT_EQ(adm_rot["payload"]["auth_source"], "configured");

    // Corrupting config on disk blocks privilege changes fail-closed, while downgrade to OPERATOR still succeeds.
    WriteBytes(cfg_path, "{broken_json");
    const auto corrupt_rep = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "Rotated#Exp!2"}});
    EXPECT_EQ(corrupt_rep["type"], "ERROR");
    EXPECT_EQ(corrupt_rep["payload"]["error_code"], "PREFLIGHT_FAILED");
    EXPECT_EQ(corrupt_rep["payload"]["detail"], "auth_config_corrupt");
    EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::ADMIN);

    const auto down_op = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", "OPERATOR"}});
    ASSERT_EQ(down_op["type"], "USER_ROLE_SWITCHED");
    EXPECT_EQ(down_op["payload"]["user_role"], "OPERATOR");
    EXPECT_EQ(down_op["payload"]["auth_source"], "none");
}

TEST(RoleAuthSaltedR2Test, CorruptWeakAndMalformedConfigsAlwaysFailClosedWithoutFallback) {
    ScopedStrictEnv env_off("0");  // Even when Policy A fallback is allowed, corrupt file MUST NOT fall back!
    RoleAuthStore store;
    const auto base = MakeScratch("corrupt_cases");
    const auto tools = base / "tools";
    const auto cfg = tools / RoleAuthStore::kConfigSubdir / RoleAuthStore::kConfigFileName;

    auto expect_corrupt = [&](const std::string& label, const std::string& raw) {
        WriteBytes(cfg, raw);
        RoleAuthSource src = RoleAuthSource::SIM_DEFAULT;
        const auto st = store.VerifyRolePasscode(tools, AuthRole::EXPERT, std::string("kuka") + "_expert", src);
        EXPECT_EQ(st, RoleAuthStatus::CONFIG_CORRUPT) << label;
        EXPECT_EQ(src, RoleAuthSource::NONE) << label;
    };

    const auto valid_cfg = MakeValidConfigJson("a", "b");
    expect_corrupt("empty_file", "");
    expect_corrupt("invalid_json", "{not_json");
    expect_corrupt("utf8_bom", std::string("\xEF\xBB\xBF") + valid_cfg.dump());
    expect_corrupt("embedded_nul", valid_cfg.dump() + std::string("\0", 1u));
    expect_corrupt("oversized_64k", std::string(RoleAuthStore::kMaxConfigBytes + 16u, ' '));

    {
        auto j = valid_cfg;
        j["schema_version"] = "role-auth-config/9.9";
        expect_corrupt("wrong_schema_version", j.dump());
    }
    {
        auto j = valid_cfg;
        j["extra_top_key"] = 1;
        expect_corrupt("unknown_top_key", j.dump());
    }
    {
        auto j = valid_cfg;
        j["require_configured_auth"] = "true";
        expect_corrupt("non_bool_require_flag", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"].erase("ADMIN");
        expect_corrupt("missing_admin_role", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["ROOT"] = j["roles"]["ADMIN"];
        expect_corrupt("extra_role_key", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["algorithm"] = "sha256";
        expect_corrupt("wrong_algorithm", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["iterations"] = 99999;
        expect_corrupt("low_iterations", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["iterations"] = 2000001;
        expect_corrupt("excessive_iterations", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["iterations"] = true;
        expect_corrupt("bool_iterations", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["iterations"] = -100000;
        expect_corrupt("negative_iterations", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["iterations"] = 100000.0;
        expect_corrupt("float_iterations", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["iterations"] = "100000";
        expect_corrupt("string_iterations", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["salt_hex"] = "00112233445566778899aabbccddee";  // 15 bytes < 16
        expect_corrupt("short_salt", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["salt_hex"] = "00112233445566778899aabbccddeef";  // odd hex length (31)
        expect_corrupt("odd_hex_salt", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["salt_hex"] = std::string(130u, 'a');  // 65 bytes > 64
        expect_corrupt("long_salt", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["EXPERT"]["salt_hex"] = "00112233445566778899aabbccddeefg";  // non-hex 'g'
        expect_corrupt("non_hex_salt", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["ADMIN"]["salt_hex"] = j["roles"]["EXPERT"]["salt_hex"];
        expect_corrupt("duplicate_role_salt", j.dump());
    }
    {
        auto j = valid_cfg;
        std::string up = j["roles"]["EXPERT"]["salt_hex"].get<std::string>();
        for (char& c : up) if (c >= 'a' && c <= 'f') c = static_cast<char>(c - 'a' + 'A');
        j["roles"]["ADMIN"]["salt_hex"] = up;
        expect_corrupt("duplicate_role_salt_mixed_case", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["ADMIN"]["hash_hex"] = "abcd";
        expect_corrupt("short_hash", j.dump());
    }
    {
        auto j = valid_cfg;
        j["roles"]["ADMIN"]["extra"] = 1;
        expect_corrupt("extra_role_entry_key", j.dump());
    }

    // auth_roles.json replaced by a directory -> CONFIG_CORRUPT
    const auto dir_case = MakeScratch("cfg_is_dir") / "tools";
    std::filesystem::create_directories(dir_case / RoleAuthStore::kConfigSubdir / RoleAuthStore::kConfigFileName);
    RoleAuthSource src = RoleAuthSource::SIM_DEFAULT;
    EXPECT_EQ(store.VerifyRolePasscode(dir_case, AuthRole::EXPERT, "any", src), RoleAuthStatus::CONFIG_CORRUPT);

    // <tools_root>/auth replaced by a regular file -> CONFIG_CORRUPT
    const auto auth_file_case = MakeScratch("auth_is_file") / "tools";
    WriteBytes(auth_file_case / RoleAuthStore::kConfigSubdir, "not_a_dir");
    EXPECT_EQ(store.VerifyRolePasscode(auth_file_case, AuthRole::EXPERT, "any", src), RoleAuthStatus::CONFIG_CORRUPT);

    // UNC network shares (\\, //, \/, /\), drive-relative paths (E:, E:tools), NTFS ADS colon, NUL & traversal -> CONFIG_CORRUPT
    for (const char* bad_root : {R"(\\127.0.0.1\share\tools)", R"(//127.0.0.1/share/tools)", R"(\/127.0.0.1\share\tools)",
                                 R"(/\127.0.0.1\share\tools)", R"(E:)", R"(E:relative_tools)", R"(E:\tools:ads_stream)",
                                 "../escape_tools", "foo/../escape"}) {
        EXPECT_EQ(store.VerifyRolePasscode(std::filesystem::path(bad_root), AuthRole::EXPERT, "any", src),
                  RoleAuthStatus::CONFIG_CORRUPT) << bad_root;
    }
    EXPECT_EQ(store.VerifyRolePasscode(std::filesystem::path(std::string("E:\\tools\0bad", 12u)), AuthRole::EXPERT, "any", src),
              RoleAuthStatus::CONFIG_CORRUPT);
    EXPECT_EQ(store.VerifyRolePasscode(std::filesystem::path{}, AuthRole::EXPERT, "any", src),
              RoleAuthStatus::CONFIG_CORRUPT);
}

#ifdef _WIN32
TEST(RoleAuthSaltedR2Test, FailClosedOnWindowsNtfsJunctionLiveIntermediateAndDangling) {
    ScopedStrictEnv env_off("0");
    RoleAuthStore store;
    const auto base = MakeScratch("win_junction");
    const auto real_dir = base / "real_target";
    const auto nested_real = real_dir / "nested";
    std::filesystem::create_directories(nested_real / RoleAuthStore::kConfigSubdir);
    WriteBytes(real_dir / RoleAuthStore::kConfigSubdir / RoleAuthStore::kConfigFileName, MakeValidConfigJson("JuncExp!1", "JuncAdm!1").dump(2));
    WriteBytes(nested_real / RoleAuthStore::kConfigSubdir / RoleAuthStore::kConfigFileName, MakeValidConfigJson("JuncExp!1", "JuncAdm!1").dump(2));

    const auto live_junc = base / "junc_tools";
    const auto dangling_junc = base / "junc_dangling";
    const auto subdir_junc_tools = base / "tools_with_auth_junc";
    std::filesystem::create_directories(subdir_junc_tools);
    const auto auth_subdir_junc = subdir_junc_tools / RoleAuthStore::kConfigSubdir;
    const auto missing_target = base / "nonexistent_target_dir";

    struct JunctionGuard {
        std::vector<std::filesystem::path> paths;
        ~JunctionGuard() {
            for (const auto& p : paths) {
                const std::string cmd = "cmd /c rmdir \"" + p.string() + "\" >nul 2>&1";
                (void)std::system(cmd.c_str());
            }
        }
    } guard{{live_junc, dangling_junc, auth_subdir_junc}};

    const std::string mk_live = "cmd /c mklink /J \"" + live_junc.string() + "\" \"" + real_dir.string() + "\" >nul 2>&1";
    const std::string mk_dang = "cmd /c mklink /J \"" + dangling_junc.string() + "\" \"" + missing_target.string() + "\" >nul 2>&1";
    const std::string mk_sub = "cmd /c mklink /J \"" + auth_subdir_junc.string() + "\" \"" + (real_dir / RoleAuthStore::kConfigSubdir).string() + "\" >nul 2>&1";
    ASSERT_EQ(std::system(mk_live.c_str()), 0);
    ASSERT_EQ(std::system(mk_dang.c_str()), 0);
    ASSERT_EQ(std::system(mk_sub.c_str()), 0);

    RoleAuthSource src = RoleAuthSource::SIM_DEFAULT;
    // 1. Live NTFS junction directly at tools_root -> CONFIG_CORRUPT (must NOT load real_dir/auth/auth_roles.json).
    EXPECT_EQ(store.VerifyRolePasscode(live_junc, AuthRole::EXPERT, "JuncExp!1", src), RoleAuthStatus::CONFIG_CORRUPT);
    EXPECT_EQ(src, RoleAuthSource::NONE);

    // 2. Live NTFS junction at intermediate parent directory -> CONFIG_CORRUPT.
    EXPECT_EQ(store.VerifyRolePasscode(live_junc / "nested", AuthRole::ADMIN, "JuncAdm!1", src), RoleAuthStatus::CONFIG_CORRUPT);
    EXPECT_EQ(src, RoleAuthSource::NONE);

    // 3. Live NTFS junction at <tools_root>/auth subdir -> CONFIG_CORRUPT.
    EXPECT_EQ(store.VerifyRolePasscode(subdir_junc_tools, AuthRole::EXPERT, "JuncExp!1", src), RoleAuthStatus::CONFIG_CORRUPT);
    EXPECT_EQ(src, RoleAuthSource::NONE);

    // 4. Dangling NTFS junction at tools_root -> CONFIG_CORRUPT (must NOT treat as absent / sim_default).
    EXPECT_EQ(store.VerifyRolePasscode(dangling_junc, AuthRole::EXPERT, std::string("kuka") + "_expert", src),
              RoleAuthStatus::CONFIG_CORRUPT);
    EXPECT_EQ(src, RoleAuthSource::NONE);
}
#else
TEST(RoleAuthSaltedR2Test, FailClosedOnPosixSymlinkLiveAndDangling) {
    ScopedStrictEnv env_off("0");
    RoleAuthStore store;
    const auto base = MakeScratch("posix_symlink");
    const auto real_dir = base / "real_target";
    WriteBytes(real_dir / RoleAuthStore::kConfigSubdir / RoleAuthStore::kConfigFileName,
               MakeValidConfigJson("SymExp!1", "SymAdm!1").dump(2));
    const auto sym_tools = base / "sym_tools";
    const auto dangling_sym = base / "dangling_sym";
    std::filesystem::create_directory_symlink(real_dir, sym_tools);
    std::filesystem::create_directory_symlink(base / "nonexistent", dangling_sym);
    RoleAuthSource src = RoleAuthSource::SIM_DEFAULT;
    EXPECT_EQ(store.VerifyRolePasscode(sym_tools, AuthRole::EXPERT, "SymExp!1", src), RoleAuthStatus::CONFIG_CORRUPT);
    EXPECT_EQ(store.VerifyRolePasscode(dangling_sym, AuthRole::EXPERT, std::string("kuka") + "_expert", src),
              RoleAuthStatus::CONFIG_CORRUPT);
}
#endif

TEST(RoleAuthSaltedR2Test, FuzzAdversarialAuthPayloadsAndConfigsZeroCrashZeroEscalation) {
    AuthIpcHarness h("fuzz_auth");
    ScopedStrictEnv env_on("1");
    const auto cfg_path = h.ws.tools_dir / RoleAuthStore::kConfigSubdir / RoleAuthStore::kConfigFileName;
    std::mt19937 rng(0xB21A074u);

    for (int i = 0; i < 300; ++i) {
        const uint32_t r = rng();
        if (i % 5 == 0) {
            std::string junk(static_cast<std::size_t>(r % 128u), '\0');
            for (char& c : junk) c = static_cast<char>(32 + (rng() % 95u));
            WriteBytes(cfg_path, junk);
        } else if (i % 5 == 1) {
            std::error_code ec;
            std::filesystem::remove(cfg_path, ec);
        }
        nlohmann::json role_v = (r % 4u == 0u) ? nlohmann::json("EXPERT")
                              : (r % 4u == 1u) ? nlohmann::json("ADMIN")
                              : (r % 4u == 2u) ? nlohmann::json("UNKNOWN_ROLE")
                                               : nlohmann::json(42);
        nlohmann::json pw_v = (r & 8u) ? nlohmann::json(std::string(static_cast<std::size_t>(r % 300u), 'z'))
                            : (r & 16u) ? nlohmann::json(12345)
                                        : nlohmann::json("bad_passcode");
        const auto rep = h.Call11("AUTH_SWITCH_USER_ROLE", {{"role", role_v}, {"passcode", pw_v}});
        ASSERT_TRUE(rep.is_object());
        EXPECT_EQ(rep["type"], "ERROR");
        EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR);
    }
}
