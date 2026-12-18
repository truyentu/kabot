#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include <atomic>
#include <csignal>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <string>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shellapi.h>
#endif

namespace {
std::atomic<bool> g_process_stop_requested{false};
static_assert(std::atomic<bool>::is_always_lock_free);
std::filesystem::path g_sim_pin_dir{};

void HandlePosixSignal(int) noexcept { g_process_stop_requested.store(true, std::memory_order_release); }
#ifdef _WIN32
BOOL WINAPI HandleWinCtrl(DWORD) noexcept { g_process_stop_requested.store(true, std::memory_order_release); return TRUE; }
std::string WideToUtf8(const wchar_t* w) {
    if (w == nullptr || w[0] == L'\0') return {};
    const int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    if (n <= 1) return {};
    std::string out(static_cast<std::size_t>(n - 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w, -1, out.data(), n, nullptr, nullptr);
    return out;
}
#endif

bool ParseUint64Strict(const std::string& s, uint64_t min_val, uint64_t max_val, uint64_t& out) noexcept {
    if (s.empty()) return false;
    uint64_t val = 0;
    for (char ch : s) {
        if (ch < '0' || ch > '9') return false;
        const uint64_t d = static_cast<uint64_t>(ch - '0');
        if (d > max_val || val > (max_val - d) / 10ULL) return false;
        val = val * 10ULL + d;
    }
    return val >= min_val && val <= max_val && (out = val, true);
}
bool IsReservedSecurityFlag(const std::string& s) noexcept { return s == "--require-mastership" || s == "--enable-ai-teaching-sim" || s == "--teaching-user-sid" || s == "--teaching-pipe-suffix"; }
bool AsciiToWstringStrict(const std::string& s, std::wstring& out) {
    out.clear(); if (s.empty()) return false; out.reserve(s.size());
    for (unsigned char ch : s) { if (ch < 0x21u || ch > 0x7Eu) { out.clear(); return false; } out.push_back(static_cast<wchar_t>(ch)); }
    return true;
}

// Simulation-only disk probe override via sim_pin_dir/sim_disk_probe (never active unless --sim-pin-dir is passed).
// Falls back to real OS DefaultDiskSpaceProbe when sim_disk_probe is absent; fails closed on malformed content.
robotcontroller::dataplane::DiskSpaceSample SimPinDiskProbe(const std::filesystem::path& path) noexcept {
    try {
        if (g_sim_pin_dir.empty()) return robotcontroller::dataplane::DefaultDiskSpaceProbe(path);
        const auto pin_file = g_sim_pin_dir / "sim_disk_probe";
        std::error_code ec;
        const auto st = std::filesystem::symlink_status(pin_file, ec);
        if (st.type() == std::filesystem::file_type::not_found) {
            return robotcontroller::dataplane::DefaultDiskSpaceProbe(path);
        }
        if (ec || st.type() != std::filesystem::file_type::regular) return {0ULL, 0ULL, false};
        const auto sz = std::filesystem::file_size(pin_file, ec);
        if (ec || sz == 0u || sz > 128u) return {0ULL, 0ULL, false};
        std::ifstream in(pin_file, std::ios::binary);
        if (!in.is_open()) return {0ULL, 0ULL, false};
        std::string raw(static_cast<std::size_t>(sz), '\0');
        in.read(raw.data(), static_cast<std::streamsize>(sz));
        if (in.gcount() != static_cast<std::streamsize>(sz) || in.bad() ||
            in.peek() != std::char_traits<char>::eof() || raw.find('\0') != std::string::npos) {
            return {0ULL, 0ULL, false};
        }
        std::istringstream iss(raw);
        iss.imbue(std::locale::classic());
        std::string cap_s, avail_s, extra;
        uint64_t cap = 0, avail = 0;
        if (!(iss >> cap_s >> avail_s) || (iss >> extra)) return {0ULL, 0ULL, false};
        if (!ParseUint64Strict(cap_s, 1ULL, std::numeric_limits<uint64_t>::max(), cap) ||
            !ParseUint64Strict(avail_s, 0ULL, cap, avail)) {
            return {0ULL, 0ULL, false};
        }
        return {cap, avail, true};
    } catch (...) {
        return {0ULL, 0ULL, false};
    }
}
}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv) {
    try {
        using namespace robotcontroller::ipc;
        ControllerDaemonConfig cfg{};
#ifdef _WIN32
        int wargc = 0;
        LPWSTR* wargv = CommandLineToArgvW(GetCommandLineW(), &wargc);
        if (wargv == nullptr) return 2;
        struct ArgvGuard { LPWSTR* p; ~ArgvGuard() { LocalFree(p); } } guard{wargv};
        const int count = wargc;
        auto arg_utf8 = [&](int idx) { return WideToUtf8(wargv[idx]); };
        auto arg_path = [&](int idx) { return std::filesystem::path(wargv[idx]); };
#else
        const int count = argc;
        auto arg_utf8 = [&](int idx) { return std::string(argv[idx]); };
        auto arg_path = [&](int idx) { return std::filesystem::path(argv[idx]); };
#endif
        bool seen_enable_teaching = false, seen_teaching_sid = false, seen_teaching_suffix = false;
        for (int i = 1; i < count; ++i) {
            const std::string arg = arg_utf8(i);
            auto has_next = [&]() { return i + 1 < count && !arg_utf8(i + 1).empty() && !IsReservedSecurityFlag(arg_utf8(i + 1)); };
            auto has_next_val = [&]() { return has_next() && arg_utf8(i + 1).rfind("--", 0) != 0; };
            uint64_t uval = 0;
            if (arg == "--rep" && has_next()) cfg.rep_endpoint = arg_utf8(++i);
            else if (arg == "--pub" && has_next()) cfg.pub_endpoint = arg_utf8(++i);
            else if (arg == "--packages-dir" && has_next()) cfg.packages_dir = arg_path(++i);
            else if (arg == "--jobs-dir" && has_next()) cfg.jobs_dir = arg_path(++i);
            else if (arg == "--tools-dir" && has_next()) cfg.tools_dir = arg_path(++i);
            else if (arg == "--data-root" && has_next()) cfg.data_root = arg_path(++i);
            else if (arg == "--session-id" && has_next()) cfg.session_id = arg_utf8(++i);
            else if (arg == "--operator-id" && has_next()) cfg.operator_id = arg_utf8(++i);
            else if (arg == "--ready-file" && has_next()) cfg.ready_file = arg_path(++i);
            else if (arg == "--stop-file" && has_next()) cfg.stop_file = arg_path(++i);
            else if (arg == "--sim-pin-dir" && has_next()) cfg.sim_pin_dir = arg_path(++i);
            else if (arg == "--initial-model" && has_next()) cfg.initial_model_id = arg_utf8(++i);
            else if (arg == "--require-mastership") cfg.require_mastership = true;
            else if (arg == "--enable-ai-teaching-sim" && !seen_enable_teaching) { seen_enable_teaching = true; cfg.enable_ai_teaching_sim = true; }
            else if (arg == "--teaching-user-sid" && !seen_teaching_sid && has_next_val()) {
                std::wstring wsid;
                if (!AsciiToWstringStrict(arg_utf8(++i), wsid) || !TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(wsid)) { std::cerr << "Invalid argument: --teaching-user-sid\n"; return 2; }
                seen_teaching_sid = true; cfg.teaching_endpoint.teaching_user_sid = std::move(wsid);
            } else if (arg == "--teaching-pipe-suffix" && !seen_teaching_suffix && has_next_val()) {
                std::wstring wsuf, tmp_pipe;
                if (!AsciiToWstringStrict(arg_utf8(++i), wsuf) || !TeachingRestrictedEndpoint::BuildPipeName(wsuf, tmp_pipe)) { std::cerr << "Invalid argument: --teaching-pipe-suffix\n"; return 2; }
                seen_teaching_suffix = true; cfg.teaching_endpoint.instance_suffix = std::move(wsuf);
            }
            else if (arg == "--mastership-ttl-ms" && has_next() && ParseUint64Strict(arg_utf8(++i), ControlAuthorityManager::kMinLeaseTtlMs, ControlAuthorityManager::kMaxLeaseTtlMs, uval)) cfg.mastership_ttl_ms = static_cast<uint32_t>(uval);
            else if (arg == "--d1-decimation-stride" && has_next() && ParseUint64Strict(arg_utf8(++i), 1ULL, 1000ULL, uval)) cfg.d1_decimation_stride = static_cast<uint32_t>(uval);
            else if (arg == "--jog-watchdog-ms" && has_next() && ParseUint64Strict(arg_utf8(++i), 1ULL, 60000ULL, uval)) cfg.jog_watchdog_ns = uval * 1000000ULL;
            else if (arg == "--cycle-sleep-us" && has_next() && ParseUint64Strict(arg_utf8(++i), 50ULL, 50000ULL, uval)) cfg.cycle_sleep_us = static_cast<uint32_t>(uval);
            else if (arg == "--pub-heartbeat-cycles" && has_next() && ParseUint64Strict(arg_utf8(++i), 0ULL, 1000000ULL, uval)) cfg.pub_heartbeat_cycles = static_cast<uint32_t>(uval);
            else if (arg == "--pub-joint-cycles" && has_next() && ParseUint64Strict(arg_utf8(++i), 0ULL, 1000000ULL, uval)) cfg.pub_joint_telemetry_cycles = static_cast<uint32_t>(uval);
            else if (arg == "--max-runtime-ms" && has_next() && ParseUint64Strict(arg_utf8(++i), 0ULL, 86400000ULL, uval)) cfg.max_runtime_ms = uval;
            else { std::cerr << "Invalid argument: " << arg << "\n"; return 2; }
        }
        if ((seen_teaching_sid || seen_teaching_suffix) && !cfg.enable_ai_teaching_sim) { std::cerr << "Invalid argument: teaching options require --enable-ai-teaching-sim\n"; return 2; }
        if (cfg.enable_ai_teaching_sim && !seen_teaching_sid) { std::cerr << "Invalid argument: --enable-ai-teaching-sim requires --teaching-user-sid\n"; return 2; }
        if (!cfg.sim_pin_dir.empty()) {
            g_sim_pin_dir = cfg.sim_pin_dir;
            cfg.disk_probe_fn = &SimPinDiskProbe;
        }

        cfg.external_stop_flag = &g_process_stop_requested;
        ControllerDaemonHost host(std::move(cfg));
        const bool ri = (std::signal(SIGINT, HandlePosixSignal) != SIG_ERR), rt = (std::signal(SIGTERM, HandlePosixSignal) != SIG_ERR);
#ifdef _WIN32
        const bool rw = (SetConsoleCtrlHandler(HandleWinCtrl, TRUE) != FALSE);
        struct SigCleanup { bool i, t, w; ~SigCleanup() noexcept { if (w) SetConsoleCtrlHandler(HandleWinCtrl, FALSE); if (i) std::signal(SIGINT, SIG_DFL); if (t) std::signal(SIGTERM, SIG_DFL); } } sig_cleanup{ri, rt, rw};
        if (!ri || !rt || !rw) return 1;
#else
        struct SigCleanup { bool i, t; ~SigCleanup() noexcept { if (i) std::signal(SIGINT, SIG_DFL); if (t) std::signal(SIGTERM, SIG_DFL); } } sig_cleanup{ri, rt};
        if (!ri || !rt) return 1;
#endif
        const DaemonStatus st = host.RunBlocking();
        return (st == DaemonStatus::OK) ? 0 : ((st == DaemonStatus::INVALID_CONFIG) ? 2 : 1);
    } catch (...) { return 1; }
}
