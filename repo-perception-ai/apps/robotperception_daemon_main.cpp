#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include <atomic>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <string>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shellapi.h>
#endif

namespace {
std::atomic<robotperception::policy::PerceptionDaemonHost*> g_perc_daemon{nullptr};
void OnSignal(int) noexcept { if (auto* d = g_perc_daemon.load(std::memory_order_acquire)) d->RequestStop(); }
#ifdef _WIN32
BOOL WINAPI OnWinCtrl(DWORD) noexcept {
    if (auto* d = g_perc_daemon.load(std::memory_order_acquire)) { d->RequestStop(); return TRUE; }
    return FALSE;
}
std::string WideToUtf8(const wchar_t* w) {
    if (w == nullptr || w[0] == L'\0') return {};
    const int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    if (n <= 1) return {};
    std::string out(static_cast<std::size_t>(n - 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w, -1, out.data(), n, nullptr, nullptr);
    return out;
}
#endif
bool ParseUintStrict(const std::string& s, uint64_t lo, uint64_t hi, uint64_t& out) noexcept {
    if (s.empty()) return false;
    uint64_t val = 0;
    for (char ch : s) {
        if (ch < '0' || ch > '9') return false;
        const uint64_t d = static_cast<uint64_t>(ch - '0');
        if (d > hi || val > (hi - d) / 10ULL) return false;
        val = val * 10ULL + d;
    }
    return val >= lo && val <= hi && (out = val, true);
}
struct SignalGuard {
    explicit SignalGuard(robotperception::policy::PerceptionDaemonHost& h) noexcept {
        g_perc_daemon.store(&h, std::memory_order_release); std::signal(SIGINT, OnSignal); std::signal(SIGTERM, OnSignal);
#ifdef _WIN32
        SetConsoleCtrlHandler(OnWinCtrl, TRUE);
#endif
    }
    ~SignalGuard() noexcept {
#ifdef _WIN32
        SetConsoleCtrlHandler(OnWinCtrl, FALSE);
#endif
        std::signal(SIGINT, SIG_DFL); std::signal(SIGTERM, SIG_DFL); g_perc_daemon.store(nullptr, std::memory_order_release);
    }
};
}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv) {
    try {
        using namespace robotperception::policy;
        PerceptionDaemonConfig cfg{};
#ifdef _WIN32
        int count = 0; LPWSTR* wargv = CommandLineToArgvW(GetCommandLineW(), &count);
        if (wargv == nullptr) return 2;
        struct WGuard { LPWSTR* p; ~WGuard() { LocalFree(p); } } wguard{wargv};
        auto arg_u8 = [&](int idx) { return WideToUtf8(wargv[idx]); };
        auto arg_path = [&](int idx) { return std::filesystem::path(wargv[idx]); };
#else
        const int count = argc;
        auto arg_u8 = [&](int idx) { return std::string(argv[idx]); };
        auto arg_path = [&](int idx) { return std::filesystem::path(argv[idx]); };
#endif
        for (int i = 1; i < count; ++i) {
            const std::string a = arg_u8(i); uint64_t uv = 0;
            auto has_next = [&]() { return i + 1 < count && !arg_u8(i + 1).empty(); };
            if (a == "--rep" && has_next()) cfg.rep_endpoint = arg_u8(++i);
            else if (a == "--data-dir" && has_next()) cfg.data_dir = arg_path(++i);
            else if (a == "--ready-file" && has_next()) cfg.ready_file = arg_path(++i);
            else if (a == "--stop-file" && has_next()) cfg.stop_file = arg_path(++i);
            else if (a == "--max-runtime-ms" && has_next() && ParseUintStrict(arg_u8(++i), 0ULL, 86400000ULL, uv)) cfg.max_runtime_ms = uv;
            else if (a == "--simulated-delay-ms" && has_next() && ParseUintStrict(arg_u8(++i), 0ULL, 10000ULL, uv)) cfg.simulated_delay_ms = static_cast<uint32_t>(uv);
            else { std::cerr << "Invalid argument: " << a << "\n"; return 2; }
        }
        PerceptionDaemonHost host(std::move(cfg)); SignalGuard sig_guard(host);
        const auto st = host.RunBlocking();
        return (st == PerceptionDaemonStatus::OK) ? 0 : ((st == PerceptionDaemonStatus::INVALID_CONFIG) ? 2 : 1);
    } catch (...) { return 1; }
}
