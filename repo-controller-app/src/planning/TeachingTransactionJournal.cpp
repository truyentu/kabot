// Non-RT Atomic Durable Teaching Approval Journal & 4-Stage OS-Synced Commit Engine (AI-TEACH-01-SH10, R3).
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <thread>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#endif
namespace robotcontroller::planning {
using JSt = TeachingJournalStatus; using ASt = TeachingApprovalStatus; using JEv = TeachingJournalEventType; using JSg = TeachingJournalStage; using RSt = TeachingRecoveredRecordState;
namespace detail {
JSt RunTeachingJournalRecovery(const std::filesystem::path&, ITeachingJournalStorageOps&, uint64_t, std::vector<TeachingRecoveredApprovalRecord>&, TeachingJournalRecoveryReport&, std::string*) noexcept;
JSt VerifyFrozenRecordJsonStrict(std::string_view, const TeachingRecoveredApprovalRecord&, std::string*) noexcept;
JSt VerifyApprovalReceiptJsonStrict(std::string_view, const TeachingRecoveredApprovalRecord&, std::string*) noexcept;
bool BuildSignedJournalFrameLine(uint64_t, std::string_view, JEv, const TeachingRecoveredApprovalRecord&, uint64_t, std::string_view, const std::vector<std::string>&, std::string&, std::string&) noexcept;
bool IsValidJournalInvalidationReason(TeachingInvalidationReason) noexcept; bool ContainsForbiddenSecretKey(std::string_view) noexcept; bool AreJournalRecCoreValid(const TeachingRecoveredApprovalRecord&) noexcept;
nlohmann::json BuildRecCommonJson(const TeachingRecoveredApprovalRecord&); bool JournalRecordsBindMatch(const TeachingRecoveredApprovalRecord&, const TeachingRecoveredApprovalRecord&) noexcept;
void SetJournalDetailNoexcept(std::string* out, std::string_view msg) noexcept { if (out != nullptr) { try { if (msg.empty()) out->clear(); else out->assign(msg.data(), msg.size()); } catch (...) { out->clear(); } } }
bool IsPathSafeNonSymlink(const std::filesystem::path& raw_p, bool expect_dir, bool allow_missing) noexcept {
    try {
        std::filesystem::path p = raw_p; auto s = p.native();
        while (s.size() > 1u && (s.back() == '/' || s.back() == '\\') && p != p.root_path()) { s.pop_back(); p = s; }
        std::error_code ec; const auto st = std::filesystem::symlink_status(p, ec);
        if (st.type() == std::filesystem::file_type::not_found) return allow_missing;
        if (ec || st.type() == std::filesystem::file_type::symlink) return false;
#ifdef _WIN32
        const DWORD a = GetFileAttributesW(p.c_str()); if (a == INVALID_FILE_ATTRIBUTES || (a & FILE_ATTRIBUTE_REPARSE_POINT) != 0u) return false;
#endif
        return expect_dir ? (st.type() == std::filesystem::file_type::directory) : (st.type() == std::filesystem::file_type::regular);
    } catch (...) { return false; }
}
}  // namespace detail
namespace {
template <typename T> bool AliasesObj(const void* p, const T& o) noexcept { return p != nullptr && std::less_equal<const void*>{}(static_cast<const void*>(&o), p) && std::less<const void*>{}(p, static_cast<const void*>(reinterpret_cast<const char*>(&o) + sizeof(T))); }
std::atomic<uint64_t> g_tmp_nonce{1ULL};
std::string UniqueSuffix(const char* tag) { return std::string(tag) + std::to_string(static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())) + "_" + std::to_string(g_tmp_nonce.fetch_add(1ULL, std::memory_order_relaxed)); }
bool PrepTarget(const std::filesystem::path& p, bool chk_reg, JSt& st, std::string* d) {
    if (p.empty()) { st = JSt::INVALID_ARGUMENT; return false; }
    if (const auto par = p.parent_path(); !par.empty()) {
        for (std::filesystem::path cur = par; !cur.empty() && cur != cur.root_path(); cur = cur.parent_path()) {
            std::error_code aec; const auto ast = std::filesystem::symlink_status(cur, aec);
            if (ast.type() == std::filesystem::file_type::not_found) continue;
            if (aec || !detail::IsPathSafeNonSymlink(cur, true, false)) { detail::SetJournalDetailNoexcept(d, "parent_dir_unsafe"); st = JSt::CORRUPT_JOURNAL; return false; }
            break;
        }
        std::error_code ec; std::filesystem::create_directories(par, ec); if (ec) { detail::SetJournalDetailNoexcept(d, "mkdir_failed"); st = JSt::IO_ERROR; return false; }
    }
    if (chk_reg && !detail::IsPathSafeNonSymlink(p, false, true)) { detail::SetJournalDetailNoexcept(d, "target_path_unsafe"); st = JSt::CORRUPT_JOURNAL; return false; }
    return true;
}
#ifdef _WIN32
JSt MapOsErr(DWORD e, std::string* d, const char* m) noexcept { detail::SetJournalDetailNoexcept(d, m); return (e == ERROR_DISK_FULL || e == ERROR_HANDLE_DISK_FULL || e == ERROR_NOT_ENOUGH_QUOTA) ? JSt::DISK_FULL : JSt::IO_ERROR; }
JSt OsReadRegular(const std::filesystem::path& p, std::size_t max_b, std::string& out, std::string* d) {
    HANDLE h = CreateFileW(p.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
    if (h == INVALID_HANDLE_VALUE) { const DWORD e = GetLastError(); return (e == ERROR_FILE_NOT_FOUND || e == ERROR_PATH_NOT_FOUND) ? (detail::SetJournalDetailNoexcept(d, "file_not_found"), JSt::NOT_FOUND) : MapOsErr(e, d, "open_read_failed"); }
    BY_HANDLE_FILE_INFORMATION fi{}; const bool ok = GetFileInformationByHandle(h, &fi) && (fi.dwFileAttributes & (FILE_ATTRIBUTE_REPARSE_POINT | FILE_ATTRIBUTE_DIRECTORY)) == 0u;
    const uint64_t sz = ok ? ((static_cast<uint64_t>(fi.nFileSizeHigh) << 32) | static_cast<uint64_t>(fi.nFileSizeLow)) : 0ULL;
    if (!ok || sz > max_b) { CloseHandle(h); detail::SetJournalDetailNoexcept(d, "file_unsafe"); return JSt::CORRUPT_JOURNAL; }
    std::string buf(static_cast<std::size_t>(sz), '\0');
    for (std::size_t off = 0u; off < buf.size();) { DWORD rd = 0u; const DWORD ch = static_cast<DWORD>((std::min)(buf.size() - off, static_cast<std::size_t>(0x40000000u))); if (!ReadFile(h, buf.data() + off, ch, &rd, nullptr) || rd == 0u) { CloseHandle(h); return JSt::IO_ERROR; } off += static_cast<std::size_t>(rd); }
    char ex = 0; DWORD erd = 0u; const bool more = ReadFile(h, &ex, 1u, &erd, nullptr) && erd > 0u; CloseHandle(h);
    if (more) return JSt::CORRUPT_JOURNAL;
    out = std::move(buf); return JSt::OK;
}
JSt OsMoveSync(const std::filesystem::path& src, const std::filesystem::path& dst, bool rep, std::string* d) noexcept {
    const DWORD fl = MOVEFILE_WRITE_THROUGH | (rep ? MOVEFILE_REPLACE_EXISTING : 0u); DWORD le = 0u;
    for (int r = 0; r < (rep ? 20 : 1); ++r) { if (MoveFileExW(src.c_str(), dst.c_str(), fl)) return JSt::OK; le = GetLastError(); if (!rep || (le != ERROR_SHARING_VIOLATION && le != ERROR_ACCESS_DENIED)) { if (rep) DeleteFileW(src.c_str()); return MapOsErr(le, d, "move_failed"); } std::this_thread::sleep_for(std::chrono::milliseconds(2)); }
    if (rep) DeleteFileW(src.c_str());
    return MapOsErr(le, d, "move_retry_exhausted");
}
JSt OsWriteSync(const std::filesystem::path& p, std::string_view b, bool app, bool& cr, std::string* d) noexcept {
    cr = false; HANDLE h = CreateFileW(p.c_str(), app ? (FILE_APPEND_DATA | SYNCHRONIZE) : GENERIC_WRITE, app ? FILE_SHARE_READ : 0u, nullptr, app ? OPEN_ALWAYS : CREATE_NEW, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
    if (h == INVALID_HANDLE_VALUE) { const DWORD e = GetLastError(); return (!app && (e == ERROR_FILE_EXISTS || e == ERROR_ALREADY_EXISTS)) ? JSt::CONFLICT : MapOsErr(e, d, "open_write_failed"); }
    cr = !app; BY_HANDLE_FILE_INFORMATION fi{};
    if (!GetFileInformationByHandle(h, &fi) || (fi.dwFileAttributes & (FILE_ATTRIBUTE_REPARSE_POINT | FILE_ATTRIBUTE_DIRECTORY)) != 0u) { CloseHandle(h); detail::SetJournalDetailNoexcept(d, "target_reparse_unsafe"); return JSt::CORRUPT_JOURNAL; }
    for (std::size_t off = 0u; off < b.size();) { DWORD w = 0u; const DWORD ch = static_cast<DWORD>((std::min)(b.size() - off, static_cast<std::size_t>(0x40000000u))); if (!WriteFile(h, b.data() + off, ch, &w, nullptr) || w == 0u) { const DWORD e = GetLastError(); CloseHandle(h); return MapOsErr(e, d, "write_failed"); } off += static_cast<std::size_t>(w); }
    if (!FlushFileBuffers(h)) { const DWORD e = GetLastError(); CloseHandle(h); return MapOsErr(e, d, "flush_failed"); }
    CloseHandle(h); return JSt::OK;
}
#else
JSt MapOsErr(int e, std::string* d, const char* m) noexcept { detail::SetJournalDetailNoexcept(d, m); return (e == ENOSPC || e == EDQUOT) ? JSt::DISK_FULL : JSt::IO_ERROR; }
JSt SyncDirPosix(const std::filesystem::path& dir, std::string* d) noexcept {
    if (dir.empty()) return JSt::OK;
    int dfd = -1; do { dfd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC); } while (dfd < 0 && errno == EINTR);
    if (dfd < 0) return MapOsErr(errno, d, "open_dir_sync_failed");
    int rc = 0; do { rc = ::fsync(dfd); } while (rc != 0 && errno == EINTR);
    const int fe = (rc != 0) ? errno : 0; const int crc = ::close(dfd);
    return (rc != 0) ? MapOsErr(fe, d, "dir_fsync_failed") : ((crc == 0) ? JSt::OK : MapOsErr(errno, d, "dir_close_failed"));
}
JSt OsReadRegular(const std::filesystem::path& p, std::size_t max_b, std::string& out, std::string* d) {
    int fd = -1; do { fd = ::open(p.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC); } while (fd < 0 && errno == EINTR);
    if (fd < 0) { const int e = errno; return (e == ENOENT) ? (detail::SetJournalDetailNoexcept(d, "file_not_found"), JSt::NOT_FOUND) : (e == ELOOP ? (detail::SetJournalDetailNoexcept(d, "file_unsafe"), JSt::CORRUPT_JOURNAL) : MapOsErr(e, d, "open_read_failed")); }
    struct stat st{}; if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size < 0 || static_cast<uint64_t>(st.st_size) > max_b) { ::close(fd); return JSt::CORRUPT_JOURNAL; }
    std::string buf(static_cast<std::size_t>(st.st_size), '\0');
    for (std::size_t off = 0u; off < buf.size();) { const ssize_t rd = ::read(fd, buf.data() + off, buf.size() - off); if (rd < 0 && errno == EINTR) continue; if (rd <= 0) { ::close(fd); return JSt::IO_ERROR; } off += static_cast<std::size_t>(rd); }
    char ex = 0; ssize_t erd = 0; do { erd = ::read(fd, &ex, 1u); } while (erd < 0 && errno == EINTR); ::close(fd);
    if (erd > 0) return JSt::CORRUPT_JOURNAL;
    out = std::move(buf); return JSt::OK;
}
JSt OsMoveSync(const std::filesystem::path& src, const std::filesystem::path& dst, bool rep, std::string* d) noexcept {
    if (rep) { if (::rename(src.c_str(), dst.c_str()) != 0) { const int e = errno; ::unlink(src.c_str()); return MapOsErr(e, d, "move_failed"); } }
    else { if (::link(src.c_str(), dst.c_str()) != 0) return MapOsErr(errno, d, "quarantine_link_failed"); if (::unlink(src.c_str()) != 0) return MapOsErr(errno, d, "quarantine_unlink_failed"); }
    return SyncDirPosix(dst.parent_path(), d);
}
JSt OsWriteSync(const std::filesystem::path& p, std::string_view b, bool app, bool& cr, std::string* d) noexcept {
    cr = false; int fd = -1; do { fd = ::open(p.c_str(), app ? (O_WRONLY | O_CREAT | O_APPEND | O_NOFOLLOW | O_CLOEXEC) : (O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC), 0600); } while (fd < 0 && errno == EINTR);
    if (fd < 0) { const int e = errno; return (!app && e == EEXIST) ? JSt::CONFLICT : MapOsErr(e, d, "open_write_failed"); }
    cr = !app;
    for (std::size_t off = 0u; off < b.size();) { const ssize_t w = ::write(fd, b.data() + off, b.size() - off); if (w < 0 && errno == EINTR) continue; if (w <= 0) { const int e = errno; ::close(fd); return MapOsErr(e, d, "write_failed"); } off += static_cast<std::size_t>(w); }
    int frc = 0; do { frc = ::fsync(fd); } while (frc != 0 && errno == EINTR);
    if (frc != 0) { const int e = errno; ::close(fd); return MapOsErr(e, d, "fsync_failed"); }
    if (::close(fd) != 0) return MapOsErr(errno, d, "close_failed");
    return app ? SyncDirPosix(p.parent_path(), d) : JSt::OK;
}
#endif
class OsDurableJournalStorage final : public ITeachingJournalStorageOps {
public:
    JSt AppendAndSync(JSg, const std::filesystem::path& p, std::string_view b, std::string* d) noexcept override { try { JSt st = JSt::OK; bool cr = false; return b.empty() ? JSt::INVALID_ARGUMENT : (!PrepTarget(p, true, st, d) ? st : OsWriteSync(p, b, true, cr, d)); } catch (...) { return JSt::IO_ERROR; } }
    JSt WriteAtomicAndSync(JSg, const std::filesystem::path& dst, std::string_view b, std::string* d) noexcept override {
        try {
            JSt st = JSt::OK; if (b.empty()) return JSt::INVALID_ARGUMENT;
            if (!PrepTarget(dst, true, st, d)) return st;
            for (int tries = 0; tries < 8; ++tries) {
                std::filesystem::path tmp = dst; tmp += UniqueSuffix(".tmp."); bool cr = false; const auto ws = OsWriteSync(tmp, b, false, cr, d);
                if (ws == JSt::CONFLICT) continue;
                if (ws != JSt::OK) { if (cr) { std::error_code rm; std::filesystem::remove(tmp, rm); } return ws; }
                return OsMoveSync(tmp, dst, true, d);
            }
            detail::SetJournalDetailNoexcept(d, "tmp_name_collision"); return JSt::IO_ERROR;
        } catch (...) { return JSt::IO_ERROR; }
    }
    JSt ReadRegularFile(const std::filesystem::path& p, std::size_t max_b, std::string& out, std::string* d) noexcept override { out.clear(); try { return OsReadRegular(p, max_b, out, d); } catch (...) { out.clear(); return JSt::IO_ERROR; } }
    JSt MoveToQuarantine(const std::filesystem::path& src, const std::filesystem::path& dst, std::string* d) noexcept override {
        try {
            std::error_code ec; const auto sst = std::filesystem::symlink_status(src, ec);
            if (sst.type() == std::filesystem::file_type::not_found) return JSt::NOT_FOUND;
            if (ec || !detail::IsPathSafeNonSymlink(src, false, false)) { detail::SetJournalDetailNoexcept(d, "quarantine_src_unsafe"); return JSt::CORRUPT_JOURNAL; }
            JSt st = JSt::OK; if (!PrepTarget(dst, false, st, d)) return st;
            std::filesystem::path fd = dst; for (int tries = 0; tries < 16 && (std::filesystem::exists(fd, ec) || ec); ++tries) { ec.clear(); fd = dst; fd += UniqueSuffix(".q"); }
            return OsMoveSync(src, fd, false, d);
        } catch (...) { return JSt::IO_ERROR; }
    }
};

TeachingRecoveredApprovalRecord MakeRecFromTx(const TeachingApprovalTransaction& tx) {
    TeachingRecoveredApprovalRecord r{}; r.approval_id = tx.approval_id; r.operation_id = tx.operation_id; r.template_id = tx.template_id; r.world_id = tx.world_id; r.owner_client_id = tx.owner_client_id; r.operator_session_id = tx.operator_session_id; r.draft_sha256 = tx.draft_sha256; r.preview_hash = tx.preview_hash; r.trajectory_digest_sha256 = tx.trajectory_digest_sha256; r.pins = tx.pins; r.world_revision = tx.world_revision; r.draft_revision = tx.draft_revision; r.mastership_epoch = tx.mastership_epoch; r.daemon_boot_epoch = tx.daemon_boot_epoch; r.committed_at_monotonic_ns = tx.committed_at_monotonic_ns; return r;
}
bool ValidateCommitTxBasic(const TeachingApprovalTransaction& tx, const TeachingRecoveredApprovalRecord& rec, std::string* d) noexcept {
    if (!detail::AreJournalRecCoreValid(rec) || tx.state != TeachingApprovalState::COMMITTING || !tx.challenge_consumed || tx.invalidation_reason != TeachingInvalidationReason::NONE || !tx.reject_reason_code.empty() || !tx.audit_receipt_id.empty() || tx.created_at_monotonic_ns == 0ULL || tx.committed_at_monotonic_ns == 0ULL || tx.committed_at_monotonic_ns < tx.created_at_monotonic_ns || tx.committed_at_monotonic_ns >= tx.expires_at_monotonic_ns || (!tx.scene_geometry_hash.empty() && tx.scene_geometry_hash != tx.pins.scene_geometry_hash) || (!tx.recipe_content_hash.empty() && tx.recipe_content_hash != tx.pins.recipe_content_hash)) { detail::SetJournalDetailNoexcept(d, "invalid_committing_tx_fields"); return false; }
    return true;
}
bool BuildArtifacts(const TeachingRecoveredApprovalRecord& rec, const SkillTemplateRecord* tpl, std::string& fj, std::string& fsha, std::string& rid, std::string& rj, std::string& rsha, std::string* d) noexcept {
    try {
        nlohmann::json base = detail::BuildRecCommonJson(rec);
        if (tpl != nullptr) {
            const bool unapp = (tpl->status == SkillTemplateStatus::DRAFT_PROPOSAL || tpl->status == SkillTemplateStatus::VERIFIED_OFFLINE);
            if (!unapp || tpl->saved_revision == 0ULL || tpl->approved_ts_ms != 0 || !tpl->manifest.template_sha256.empty() || tpl->manifest.schema_version != kSkillTemplateSchemaV11 || !tpl->manifest.teaching_pins.has_value() || tpl->manifest.template_id != rec.template_id || VerifyTeachingExecutionPinsMatch(*tpl->manifest.teaching_pins, rec.pins, nullptr) != TeachingHashStatus::OK) { detail::SetJournalDetailNoexcept(d, "template_v11_binding_or_status_invalid"); return false; }
            SkillTemplateRecord fr = *tpl; fr.status = SkillTemplateStatus::APPROVED_FROZEN; const uint64_t ms = rec.committed_at_monotonic_ns / 1000000ULL;
            fr.approved_ts_ms = (ms == 0ULL) ? 1 : static_cast<int64_t>((std::min)(ms, static_cast<uint64_t>(0x7FFFFFFFFFFFFFFFULL)));
            fr.manifest.template_sha256 = ComputeSkillTemplateSha256(fr.manifest); std::string sd;
            if (!SerializeTeachingManifestV11RecordJson(fr, fj, &sd)) { detail::SetJournalDetailNoexcept(d, sd.empty() ? "serialize_v11_failed" : sd); return false; }
        } else { nlohmann::json fd = base; fd["schema"] = kTeachingApprovedRecordSchemaV10; fj = fd.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict) + "\n"; }
        fsha = ComputeSha256Hex(fj.data(), fj.size()); if (!IsValidTeachingSha256Hex64(fsha)) return false;
        const std::string pre = "teaching-approval-receipt/1.0|" + rec.approval_id + "|" + rec.operation_id + "|" + rec.preview_hash + "|" + std::to_string(rec.draft_revision) + "|" + std::to_string(rec.committed_at_monotonic_ns) + "|" + fsha;
        const std::string rh = ComputeSha256Hex(pre.data(), pre.size()); if (!IsValidTeachingSha256Hex64(rh)) return false;
        rid.assign("rcpt_"); rid.append(rh.data(), 32u); if (!IsSafeTeachingApprovalId(rid)) return false;
        base["schema"] = kTeachingApprovalReceiptSchemaV10; base["audit_receipt_id"] = rid; base["frozen_record_sha256"] = fsha;
        rj = base.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict) + "\n"; rsha = ComputeSha256Hex(rj.data(), rj.size()); return IsValidTeachingSha256Hex64(rsha);
    } catch (...) { detail::SetJournalDetailNoexcept(d, "build_artifacts_exception"); return false; }
}
struct JRegEntry { TeachingTransactionJournal* j = nullptr; JSt (*ready_chk)(const TeachingTransactionJournal*, std::string_view, bool, std::string*) noexcept = nullptr; void (*drop_beg)(TeachingTransactionJournal*, std::string_view) noexcept = nullptr; };
struct JReg { std::mutex mtx; std::vector<JRegEntry> live; };
JReg& JournalReg() noexcept { static JReg kReg; return kReg; }
JRegEntry LookupEntry(ITeachingApprovalCommitSink* s) noexcept { if (s == nullptr) return {}; auto& reg = JournalReg(); std::lock_guard<std::mutex> lk(reg.mtx); for (const auto& e : reg.live) { if (static_cast<const ITeachingApprovalCommitSink*>(e.j) == s) return e; } return {}; }
}  // namespace
struct TeachingTransactionJournal::Impl {
    Impl(std::filesystem::path d, ITeachingJournalStorageOps* o) : dir(std::move(d)), ops(o != nullptr ? o : &TeachingTransactionJournal::DefaultOsStorageOps()) {}
    std::filesystem::path dir; ITeachingJournalStorageOps* ops = nullptr; mutable std::mutex mtx;
    bool recovered = false, corrupt = false, req_rec = true; uint64_t last_seq = 0ULL; std::string last_hash = kTeachingJournalGenesisHash64;
    TeachingJournalRecoveryReport last_rep{}; std::vector<TeachingRecoveredApprovalRecord> recs, begins;
    std::filesystem::path JP() const { return dir / "approval_journal.jsonl"; } std::filesystem::path FP(std::string_view id) const { return dir / "frozen" / (std::string(id) + ".frozen.json"); }
    std::filesystem::path RP(std::string_view id) const { return dir / "receipts" / (std::string(id) + ".receipt.json"); } std::filesystem::path QP(std::string_view n) const { return dir / "quarantine" / std::string(n); }
    TeachingRecoveredApprovalRecord* FindLocked(std::string_view id) noexcept { for (auto& r : recs) { if (r.approval_id == id) return &r; } return nullptr; }
    const TeachingRecoveredApprovalRecord* FindBeginLocked(std::string_view id) const noexcept { for (const auto& b : begins) { if (b.approval_id == id) return &b; } return nullptr; }
    bool PopBeginLocked(std::string_view id, TeachingRecoveredApprovalRecord* out = nullptr) noexcept { for (auto it = begins.begin(); it != begins.end(); ++it) { if (it->approval_id == id) { if (out != nullptr) *out = std::move(*it); begins.erase(it); return true; } } return false; }
    bool OpBlockedLocked(std::string_view op) const noexcept { for (const auto& r : recs) { if (r.operation_id == op && (r.state == RSt::COMMITTED || r.state == RSt::QUARANTINED_INCOMPLETE || r.state == RSt::QUARANTINED_CORRUPT)) return true; } return false; }
    JSt BlockedStatusLocked(std::string* d) const noexcept {
        if (!recovered || corrupt) { detail::SetJournalDetailNoexcept(d, corrupt ? "journal_corrupt_recovery_required" : "journal_not_recovered"); return corrupt ? JSt::CORRUPT_JOURNAL : JSt::NOT_RECOVERED; }
        if (req_rec || last_seq + 4ULL >= kMaxTeachingJournalFrames) { detail::SetJournalDetailNoexcept(d, req_rec ? "journal_pending_recovery_after_io_fault" : "journal_max_frames_reached"); return JSt::RECOVERY_REQUIRED; }
        return JSt::OK;
    }
    JSt AppendEvLocked(JSg sg, JEv ev, const TeachingRecoveredApprovalRecord& rec, uint64_t ts, std::string_view code, std::string* d) {
        std::string l, h, det; const uint64_t ns = last_seq + 1ULL;
        if (!detail::BuildSignedJournalFrameLine(ns, last_hash, ev, rec, ts, code, {}, l, h)) { detail::SetJournalDetailNoexcept(d, "build_frame_failed"); return JSt::INVALID_ARGUMENT; }
        if (detail::ContainsForbiddenSecretKey(l)) { detail::SetJournalDetailNoexcept(d, "secret_leak_blocked"); return JSt::SECRET_LEAK_BLOCKED; }
        if (const auto st = ops->AppendAndSync(sg, JP(), l, &det); st != JSt::OK) { req_rec = true; detail::SetJournalDetailNoexcept(d, det); return st; }
        last_seq = ns; last_hash = std::move(h); detail::SetJournalDetailNoexcept(d, "OK"); return JSt::OK;
    }
    JSt FindLockedOut(std::string_view k, bool by_aid, TeachingRecoveredApprovalRecord& out) const noexcept {
        if (!recovered || corrupt) return corrupt ? JSt::CORRUPT_JOURNAL : JSt::NOT_RECOVERED;
        if (by_aid) { for (const auto& r : recs) { if (r.approval_id == k && r.state == RSt::COMMITTED) { out = r; out.auto_replay_authorized = false; out.live_permission_valid = false; return JSt::OK; } } }
        else { for (auto it = recs.rbegin(); it != recs.rend(); ++it) { if (it->operation_id == k) { out = *it; out.auto_replay_authorized = false; out.live_permission_valid = false; return JSt::OK; } } }
        return JSt::NOT_FOUND;
    }
    JSt Find(std::string_view k_v, bool by_aid, TeachingRecoveredApprovalRecord& out) const noexcept { try { const std::string k(k_v); out = {}; if (!IsSafeTeachingApprovalId(k)) return JSt::INVALID_ARGUMENT; std::lock_guard<std::mutex> lk(mtx); return FindLockedOut(k, by_aid, out); } catch (...) { out = {}; return JSt::INTERNAL_ERROR; } }
    JSt ReadArt(std::string_view id_v, bool frozen, std::string& out_j, std::string* d) const noexcept {
        try {
            const std::string id(id_v); out_j.clear(); if (!IsSafeTeachingApprovalId(id)) return JSt::INVALID_ARGUMENT;
            std::lock_guard<std::mutex> lk(mtx); TeachingRecoveredApprovalRecord rec{}; std::string raw, det;
            auto ret = [&](JSt st, std::string_view m) noexcept { if (d != &out_j) detail::SetJournalDetailNoexcept(d, m); return st; };
            if (const auto st = FindLockedOut(id, true, rec); st != JSt::OK) return ret(st, "committed_record_not_found");
            if (const auto rs = ops->ReadRegularFile(frozen ? FP(id) : RP(id), kMaxCanonicalJsonBytes, raw, &det); rs != JSt::OK) return ret(rs, det);
            if (ComputeSha256Hex(raw.data(), raw.size()) != (frozen ? rec.frozen_record_sha256 : rec.receipt_sha256)) return ret(JSt::CHECKSUM_MISMATCH, "artifact_sha256_mismatch");
            if (const auto vs = frozen ? detail::VerifyFrozenRecordJsonStrict(raw, rec, &det) : detail::VerifyApprovalReceiptJsonStrict(raw, rec, &det); vs != JSt::OK) return ret(vs, det);
            out_j = std::move(raw); return ret(JSt::OK, "OK");
        } catch (...) { out_j.clear(); return JSt::INTERNAL_ERROR; }
    }
};
ITeachingJournalStorageOps& TeachingTransactionJournal::DefaultOsStorageOps() noexcept { static OsDurableJournalStorage kDef; return kDef; }
TeachingTransactionJournal::TeachingTransactionJournal(std::filesystem::path d, ITeachingJournalStorageOps* o) : impl_(std::make_unique<Impl>(std::move(d), o)) {
    auto rc = +[](const TeachingTransactionJournal* j, std::string_view op, bool chk, std::string* det) noexcept -> JSt { std::lock_guard<std::mutex> lk(j->impl_->mtx); if (const auto bs = j->impl_->BlockedStatusLocked(det); bs != JSt::OK) return bs; return (chk && j->impl_->OpBlockedLocked(op)) ? (detail::SetJournalDetailNoexcept(det, "operation_already_committed_or_quarantined_in_journal"), JSt::CONFLICT) : JSt::OK; };
    auto db = +[](TeachingTransactionJournal* j, std::string_view aid) noexcept { std::lock_guard<std::mutex> lk(j->impl_->mtx); (void)j->impl_->PopBeginLocked(aid); };
    auto& reg = JournalReg(); std::lock_guard<std::mutex> lk(reg.mtx); reg.live.push_back({this, rc, db});
}
TeachingTransactionJournal::~TeachingTransactionJournal() noexcept { auto& reg = JournalReg(); std::lock_guard<std::mutex> lk(reg.mtx); reg.live.erase(std::remove_if(reg.live.begin(), reg.live.end(), [&](const JRegEntry& e) { return e.j == this; }), reg.live.end()); }
JSt TeachingTransactionJournal::Recover(uint64_t boot, TeachingJournalRecoveryReport& out, std::string* d) noexcept {
    auto fail = [&](JSt st, std::string_view m) noexcept { out = {}; out.status = st; out.recovery_required = true; out.journal_corrupt = (st == JSt::CORRUPT_JOURNAL || st == JSt::CHECKSUM_MISMATCH || st == JSt::SECRET_LEAK_BLOCKED); detail::SetJournalDetailNoexcept(&out.detail, m); if (!AliasesObj(d, out)) detail::SetJournalDetailNoexcept(d, m); return st; };
    try {
        if (boot == 0ULL || impl_->dir.empty()) return fail(JSt::INVALID_ARGUMENT, "invalid_boot_epoch_or_journal_dir");
        std::lock_guard<std::mutex> lk(impl_->mtx); std::vector<TeachingRecoveredApprovalRecord> recs; TeachingJournalRecoveryReport rep{}; std::string det;
        const auto st = detail::RunTeachingJournalRecovery(impl_->dir, *impl_->ops, boot, recs, rep, &det);
        std::string nh = rep.last_valid_frame_sha256.empty() ? std::string(kTeachingJournalGenesisHash64) : rep.last_valid_frame_sha256;
        out = rep; impl_->last_rep = std::move(rep); impl_->begins.clear();
        if (st == JSt::OK || st == JSt::RECOVERY_REQUIRED) { impl_->recs = std::move(recs); impl_->last_seq = impl_->last_rep.last_valid_seq; impl_->last_hash = std::move(nh); impl_->recovered = true; impl_->corrupt = false; impl_->req_rec = false; }
        else { impl_->recs.clear(); impl_->recovered = false; impl_->req_rec = true; impl_->corrupt = (st == JSt::CORRUPT_JOURNAL || st == JSt::CHECKSUM_MISMATCH || st == JSt::SECRET_LEAK_BLOCKED); }
        if (!AliasesObj(d, out)) detail::SetJournalDetailNoexcept(d, det.empty() ? impl_->last_rep.detail : det);
        return st;
    } catch (...) { return fail(JSt::INTERNAL_ERROR, "recover_exception"); }
}
bool TeachingTransactionJournal::IsReadyForMutation() const noexcept { std::lock_guard<std::mutex> lk(impl_->mtx); return impl_->recovered && !impl_->corrupt && !impl_->req_rec && (impl_->last_seq + 4ULL < kMaxTeachingJournalFrames); }
bool TeachingTransactionJournal::IsRecoveryRequired() const noexcept { std::lock_guard<std::mutex> lk(impl_->mtx); return !impl_->recovered || impl_->corrupt || impl_->req_rec; }
bool TeachingTransactionJournal::IsJournalCorrupt() const noexcept { std::lock_guard<std::mutex> lk(impl_->mtx); return impl_->corrupt; }
TeachingJournalRecoveryReport TeachingTransactionJournal::LastRecoveryReport() const { std::lock_guard<std::mutex> lk(impl_->mtx); return impl_->last_rep; }
ASt TeachingTransactionJournal::PersistCommittedApproval(const TeachingApprovalTransaction& tx, std::string& rid, std::string* d) noexcept { return PersistCommittedApprovalWithTemplate(tx, nullptr, rid, d); }
ASt TeachingTransactionJournal::PersistCommittedApprovalWithTemplate(const TeachingApprovalTransaction& tx, const SkillTemplateRecord* tpl, std::string& out_rid, std::string* out_det) noexcept {
    auto fail = [&](ASt st, std::string_view m) noexcept { out_rid.clear(); if (out_det != &out_rid) detail::SetJournalDetailNoexcept(out_det, m); return st; };
    try {
        out_rid.clear(); std::string vd, fj, fsha, rid, rj, rsha, idet, rbf, rbr; TeachingRecoveredApprovalRecord rec = MakeRecFromTx(tx);
        if (!ValidateCommitTxBasic(tx, rec, &vd)) return fail(ASt::INVALID_ARGUMENT, vd);
        if (!BuildArtifacts(rec, tpl, fj, fsha, rid, rj, rsha, &vd)) return fail(ASt::PREVIEW_INVALID_OR_DRIFT, vd.empty() ? "build_artifacts_failed" : vd);
        std::lock_guard<std::mutex> lk(impl_->mtx);
        if (impl_->BlockedStatusLocked(&vd) != JSt::OK) return fail(ASt::AUDIT_UNAVAILABLE, vd);
        if (impl_->OpBlockedLocked(tx.operation_id) || impl_->FindLocked(tx.approval_id) != nullptr) return fail(ASt::REVISION_CAS_CONFLICT, "duplicate_or_quarantined_approval_in_journal");
        rec.audit_receipt_id = rid; rec.frozen_record_sha256 = fsha; rec.receipt_sha256 = rsha;
        if (const auto* beg = impl_->FindBeginLocked(tx.approval_id); beg != nullptr && !detail::JournalRecordsBindMatch(*beg, rec)) return fail(ASt::PREVIEW_INVALID_OR_DRIFT, "commit_record_begin_binding_mismatch");
        auto fail_io = [&](std::string_view m) { impl_->req_rec = true; impl_->PopBeginLocked(tx.approval_id); rec.state = RSt::QUARANTINED_INCOMPLETE; try { rec.quarantine_reason = "commit_io_fault"; impl_->recs.push_back(std::move(rec)); } catch (...) {} return fail(ASt::PERSISTENCE_FAILED, (idet.empty() || idet == "OK") ? m : std::string_view(idet)); };
        rec.intent_seq = impl_->last_seq + 1ULL; if (impl_->AppendEvLocked(JSg::APPEND_COMMIT_INTENT, JEv::APPROVAL_COMMIT_INTENT, rec, tx.committed_at_monotonic_ns, "OK", &idet) != JSt::OK) return fail_io("append_intent_failed");
        rec.audit_seq = impl_->last_seq + 1ULL; if (impl_->AppendEvLocked(JSg::APPEND_AUDIT, JEv::APPROVAL_AUDIT, rec, tx.committed_at_monotonic_ns, "OK", &idet) != JSt::OK) return fail_io("append_audit_failed");
        const auto fp = impl_->FP(tx.approval_id), rp = impl_->RP(tx.approval_id);
        if (impl_->ops->WriteAtomicAndSync(JSg::WRITE_FROZEN_RECORD, fp, fj, &idet) != JSt::OK) return fail_io("write_frozen_failed");
        if (impl_->ops->WriteAtomicAndSync(JSg::WRITE_APPROVAL_RECEIPT, rp, rj, &idet) != JSt::OK) return fail_io("write_receipt_failed");
        if (impl_->ops->ReadRegularFile(fp, kMaxCanonicalJsonBytes, rbf, &idet) != JSt::OK || ComputeSha256Hex(rbf.data(), rbf.size()) != fsha || impl_->ops->ReadRegularFile(rp, kMaxCanonicalJsonBytes, rbr, &idet) != JSt::OK || ComputeSha256Hex(rbr.data(), rbr.size()) != rsha) return fail_io("artifact_readback_sha256_mismatch");
        rec.committed_seq = impl_->last_seq + 1ULL; if (impl_->AppendEvLocked(JSg::APPEND_COMMITTED_MARKER, JEv::APPROVAL_COMMITTED, rec, tx.committed_at_monotonic_ns, "OK", &idet) != JSt::OK) return fail_io("append_committed_failed");
        impl_->PopBeginLocked(tx.approval_id); rec.state = RSt::COMMITTED; impl_->recs.push_back(std::move(rec)); out_rid = std::move(rid);
        if (out_det != &out_rid) detail::SetJournalDetailNoexcept(out_det, "OK");
        return ASt::OK;
    } catch (...) { return fail(ASt::PERSISTENCE_FAILED, "journal_commit_exception"); }
}
JSt TeachingTransactionJournal::RecordBegin(const TeachingApprovalTransaction& tx, std::string* d) noexcept {
    try {
        std::lock_guard<std::mutex> lk(impl_->mtx); std::string det;
        if (const auto bs = impl_->BlockedStatusLocked(&det); bs != JSt::OK) { detail::SetJournalDetailNoexcept(d, det); return bs; }
        if (impl_->FindLocked(tx.approval_id) != nullptr || impl_->OpBlockedLocked(tx.operation_id)) { detail::SetJournalDetailNoexcept(d, "duplicate_or_quarantined_operation"); return JSt::CONFLICT; }
        for (const auto& b : impl_->begins) { if (b.approval_id == tx.approval_id || b.operation_id == tx.operation_id) { detail::SetJournalDetailNoexcept(d, "duplicate_in_flight_begin"); return JSt::CONFLICT; } }
        TeachingRecoveredApprovalRecord rec = MakeRecFromTx(tx);
        if (const auto st = impl_->AppendEvLocked(JSg::APPEND_BEGIN, JEv::APPROVAL_BEGIN, rec, tx.created_at_monotonic_ns, "OK", d); st != JSt::OK) return st;
        impl_->begins.push_back(std::move(rec)); return JSt::OK;
    } catch (...) { return JSt::INTERNAL_ERROR; }
}
JSt TeachingTransactionJournal::RecordReject(const TeachingApprovalTransaction& tx, std::string* d) noexcept {
    try {
        std::lock_guard<std::mutex> lk(impl_->mtx); std::string det;
        if (const auto bs = impl_->BlockedStatusLocked(&det); bs != JSt::OK) { detail::SetJournalDetailNoexcept(d, det); return bs; }
        if (!IsSafeTeachingApprovalId(tx.reject_reason_code)) return JSt::INVALID_ARGUMENT;
        if (impl_->FindLocked(tx.approval_id) != nullptr) return JSt::CONFLICT;
        TeachingRecoveredApprovalRecord rec = MakeRecFromTx(tx); rec.reject_reason_code = tx.reject_reason_code;
        if (const auto* beg = impl_->FindBeginLocked(tx.approval_id); beg != nullptr && !detail::JournalRecordsBindMatch(*beg, rec)) { detail::SetJournalDetailNoexcept(d, "reject_record_begin_binding_mismatch"); return JSt::CONFLICT; }
        if (const auto st = impl_->AppendEvLocked(JSg::APPEND_REJECTED, JEv::APPROVAL_REJECTED, rec, tx.created_at_monotonic_ns, tx.reject_reason_code, d); st != JSt::OK) return st;
        impl_->PopBeginLocked(tx.approval_id); rec.state = RSt::REJECTED; impl_->recs.push_back(std::move(rec)); return JSt::OK;
    } catch (...) { return JSt::INTERNAL_ERROR; }
}
JSt TeachingTransactionJournal::RecordInvalidation(const TeachingApprovalTransaction& tx, uint64_t now_ns, std::string* d) noexcept {
    try {
        if (!detail::IsValidJournalInvalidationReason(tx.invalidation_reason)) { detail::SetJournalDetailNoexcept(d, "invalid_invalidation_reason"); return JSt::INVALID_ARGUMENT; }
        std::lock_guard<std::mutex> lk(impl_->mtx); TeachingRecoveredApprovalRecord* ex = impl_->FindLocked(tx.approval_id), mv{}; bool from_begin = false;
        if (ex == nullptr && impl_->PopBeginLocked(tx.approval_id, &mv)) { from_begin = true; impl_->recs.push_back(std::move(mv)); ex = &impl_->recs.back(); }
        if (ex == nullptr) return JSt::NOT_FOUND;
        if (!from_begin && ex->state != RSt::COMMITTED) { detail::SetJournalDetailNoexcept(d, "already_non_committed"); return JSt::OK; }
        ex->state = RSt::INVALIDATED; ex->invalidation_reason = tx.invalidation_reason; ex->quarantine_reason.clear();
        if (!impl_->recovered || impl_->corrupt || impl_->req_rec || impl_->last_seq >= kMaxTeachingJournalFrames) { impl_->req_rec = true; detail::SetJournalDetailNoexcept(d, impl_->last_seq >= kMaxTeachingJournalFrames ? "journal_max_frames_reached" : "invalidation_in_memory_only"); return impl_->corrupt ? JSt::CORRUPT_JOURNAL : JSt::RECOVERY_REQUIRED; }
        if (const auto st = impl_->AppendEvLocked(JSg::APPEND_INVALIDATED, JEv::APPROVAL_INVALIDATED, *ex, (now_ns > 0ULL) ? now_ns : tx.created_at_monotonic_ns, ToString(tx.invalidation_reason), d); st != JSt::OK) return st;
        std::string qd; const auto m1 = impl_->ops->MoveToQuarantine(impl_->FP(tx.approval_id), impl_->QP(tx.approval_id + ".invalidated.frozen.json"), &qd), m2 = impl_->ops->MoveToQuarantine(impl_->RP(tx.approval_id), impl_->QP(tx.approval_id + ".invalidated.receipt.json"), &qd);
        if ((m1 != JSt::OK && m1 != JSt::NOT_FOUND) || (m2 != JSt::OK && m2 != JSt::NOT_FOUND)) impl_->req_rec = true;
        return JSt::OK;
    } catch (...) { return JSt::INTERNAL_ERROR; }
}
JSt TeachingTransactionJournal::FindCommittedReceiptByApprovalId(std::string_view id, TeachingRecoveredApprovalRecord& o) const noexcept { return impl_->Find(id, true, o); }
JSt TeachingTransactionJournal::FindLatestRecordByOperationId(std::string_view op, TeachingRecoveredApprovalRecord& o) const noexcept { return impl_->Find(op, false, o); }
JSt TeachingTransactionJournal::ReadVerifiedFrozenRecord(std::string_view id, std::string& o, std::string* d) const noexcept { return impl_->ReadArt(id, true, o, d); }
JSt TeachingTransactionJournal::ReadVerifiedReceipt(std::string_view id, std::string& o, std::string* d) const noexcept { return impl_->ReadArt(id, false, o, d); }
std::vector<TeachingRecoveredApprovalRecord> TeachingTransactionJournal::ListRecords() const { std::lock_guard<std::mutex> lk(impl_->mtx); return impl_->recs; }

namespace detail {
static ASt MapJSt(JSt st, bool rej) noexcept { return (st == JSt::OK) ? ASt::OK : (st == JSt::CONFLICT ? (rej ? ASt::ILLEGAL_STATE_TRANSITION : ASt::REVISION_CAS_CONFLICT) : ((st == JSt::NOT_RECOVERED || st == JSt::CORRUPT_JOURNAL || st == JSt::RECOVERY_REQUIRED) ? ASt::AUDIT_UNAVAILABLE : ASt::PERSISTENCE_FAILED)); }
bool IsLiveTeachingJournalSink(ITeachingApprovalCommitSink* s) noexcept { return LookupEntry(s).j != nullptr; }
ASt CheckJournalReadyForTxOp(ITeachingApprovalCommitSink* s, std::string_view op, bool chk_op, std::string* d) noexcept { const auto ent = LookupEntry(s); if (ent.j == nullptr || ent.ready_chk == nullptr) return ASt::OK; const auto st = ent.ready_chk(ent.j, op, chk_op, d); return (st == JSt::OK) ? ASt::OK : (st == JSt::CONFLICT ? ASt::REVISION_CAS_CONFLICT : ASt::AUDIT_UNAVAILABLE); }
void DropJournalExpiredBegin(ITeachingApprovalCommitSink* s, std::string_view aid) noexcept { if (const auto ent = LookupEntry(s); ent.j != nullptr && ent.drop_beg != nullptr) ent.drop_beg(ent.j, aid); }
ASt RecordJournalBeginFromTx(ITeachingApprovalCommitSink* s, const TeachingApprovalTransaction& tx, std::string* d) noexcept { auto* j = LookupEntry(s).j; return (j == nullptr) ? ASt::OK : MapJSt(j->RecordBegin(tx, d), false); }
ASt PersistJournalCommitFromTx(ITeachingApprovalCommitSink* s, const TeachingApprovalTransaction& tx, const SkillTemplateRecord* t, std::string& r, std::string* d) noexcept { if (s == nullptr) return ASt::INVALID_ARGUMENT; auto* j = LookupEntry(s).j; return (j != nullptr) ? j->PersistCommittedApprovalWithTemplate(tx, t, r, d) : s->PersistCommittedApproval(tx, r, d); }
ASt RecordJournalRejectFromTx(ITeachingApprovalCommitSink* s, const TeachingApprovalTransaction& tx, std::string* d) noexcept { auto* j = LookupEntry(s).j; return (j == nullptr) ? ASt::OK : MapJSt(j->RecordReject(tx, d), true); }
void RecordJournalInvalidationBestEffort(ITeachingApprovalCommitSink* s, const TeachingApprovalTransaction& tx, uint64_t ts) noexcept { if (auto* j = LookupEntry(s).j; j != nullptr && IsValidJournalInvalidationReason(tx.invalidation_reason)) (void)j->RecordInvalidation(tx, ts, nullptr); }
}  // namespace detail
}  // namespace robotcontroller::planning
