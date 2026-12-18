// Immutable TeachingWorldSnapshot builder, authoritative canonical digests & runtime verification (AI-TEACH-01-CF01, R3).
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotcontroller::planning {
namespace detail {
TeachingWorldStatus ParseAndValidateSemanticWorldJson(
    std::string_view raw_json, uint64_t captured_monotonic_ns,
    const TeachingWorldValidationPolicy& policy, TeachingWorldSnapshot& out_snap,
    std::string& out_detail) noexcept;
}  // namespace detail

namespace {

inline double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }

template <std::size_t N>
nlohmann::json CleanArrayJson(const std::array<double, N>& a) {
    nlohmann::json arr = nlohmann::json::array();
    for (double v : a) { arr.push_back(CleanZero(v)); }
    return arr;
}

nlohmann::json SortedObjectsJson(const std::vector<TeachingWorldObject>& items) {
    std::vector<const TeachingWorldObject*> ptrs; ptrs.reserve(items.size());
    for (const auto& x : items) { ptrs.push_back(&x); }
    std::sort(ptrs.begin(), ptrs.end(), [](const TeachingWorldObject* a, const TeachingWorldObject* b) { return a->object_id < b->object_id; });
    nlohmann::json arr = nlohmann::json::array();
    for (const auto* p : ptrs) arr.push_back(nlohmann::json{{"frame_id", p->frame_id}, {"object_id", p->object_id}, {"obstacle_id", p->obstacle_id}});
    return arr;
}

std::string ComputeSceneGeometryHash(const TeachingWorldSnapshot& s) {
    std::vector<const TeachingWorldFrame*> fptrs; fptrs.reserve(s.frames.size());
    for (const auto& f : s.frames) { fptrs.push_back(&f); }
    std::sort(fptrs.begin(), fptrs.end(), [](const TeachingWorldFrame* a, const TeachingWorldFrame* b) { return a->frame_id < b->frame_id; });
    nlohmann::json fj = nlohmann::json::array();
    for (const auto* f : fptrs) {
        fj.push_back(nlohmann::json{{"frame_id", f->frame_id}, {"parent_id", f->parent_id}, {"transform_parent_to_frame", CleanArrayJson(f->transform_parent_to_frame)}});
    }
    std::vector<const TeachingWorldObb*> optrs; optrs.reserve(s.obstacles.size());
    for (const auto& o : s.obstacles) { optrs.push_back(&o); }
    std::sort(optrs.begin(), optrs.end(), [](const TeachingWorldObb* a, const TeachingWorldObb* b) { return a->obstacle_id < b->obstacle_id; });
    nlohmann::json oj = nlohmann::json::array();
    for (const auto* o : optrs) {
        oj.push_back(nlohmann::json{{"center_mm", CleanArrayJson(o->center_mm)}, {"frame_id", o->frame_id}, {"half_extents_mm", CleanArrayJson(o->half_extents_mm)},
                                    {"kind", o->kind}, {"obstacle_id", o->obstacle_id}, {"quat_wxyz", CleanArrayJson(o->quat_wxyz)}});
    }
    std::vector<const TeachingWorldSeam*> sptrs; sptrs.reserve(s.seams.size());
    for (const auto& sm : s.seams) { sptrs.push_back(&sm); }
    std::sort(sptrs.begin(), sptrs.end(), [](const TeachingWorldSeam* a, const TeachingWorldSeam* b) { return a->seam_id < b->seam_id; });
    nlohmann::json smj = nlohmann::json::array();
    for (const auto* sm : sptrs) {
        std::vector<std::string> recipes = sm->approved_recipe_ids;
        std::sort(recipes.begin(), recipes.end());
        smj.push_back(nlohmann::json{{"approved_recipe_ids", std::move(recipes)}, {"entry_pose_ref", sm->entry_pose_ref}, {"exit_pose_ref", sm->exit_pose_ref},
                                     {"frame_id", sm->frame_id}, {"path_ref", sm->path_ref}, {"seam_id", sm->seam_id}, {"workpiece_id", sm->workpiece_id}});
    }
    const nlohmann::json geom{{"clamps", SortedObjectsJson(s.clamps)}, {"fixtures", SortedObjectsJson(s.fixtures)}, {"frames", std::move(fj)},
                              {"obstacles", std::move(oj)}, {"schema", "teaching-scene-geometry/1.0"}, {"seams", std::move(smj)}, {"workpieces", SortedObjectsJson(s.workpieces)}};
    const std::string dump = geom.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
    return ComputeSha256Hex(dump.data(), dump.size());
}

bool HasInList(const std::vector<TeachingWorldObject>& list, std::string_view id) noexcept {
    for (const auto& obj : list) { if (obj.object_id == id) { return true; } }
    return false;
}

bool IsSafeCatalogIdFast(std::string_view s) noexcept {
    if (s.empty() || s.size() > 128u) { return false; }
    for (unsigned char c : s) {
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) { return false; }
    }
    if (s.size() == 3u || s.size() == 4u) {
        char u[4]{};
        for (std::size_t i = 0u; i < s.size(); ++i) {
            const char c = s[i]; u[i] = (c >= 'a' && c <= 'z') ? static_cast<char>(c - 32) : c;
        }
        const std::string_view sv(u, s.size());
        if (s.size() == 3u && (sv == "CON" || sv == "PRN" || sv == "AUX" || sv == "NUL")) { return false; }
        if (s.size() == 4u && (sv.substr(0u, 3u) == "COM" || sv.substr(0u, 3u) == "LPT") && u[3] >= '1' && u[3] <= '9') { return false; }
    }
    return true;
}

bool IsNegZero(double v) noexcept { return v == 0.0 && std::signbit(v); }
bool SameCleanDouble(double a, double b) noexcept {
    return std::isfinite(a) && std::isfinite(b) && !IsNegZero(a) && !IsNegZero(b) && a == b;
}
template <std::size_t N>
bool SameCleanArr(const std::array<double, N>& a, const std::array<double, N>& b) noexcept {
    for (std::size_t i = 0u; i < N; ++i) { if (!SameCleanDouble(a[i], b[i])) { return false; } }
    return true;
}
template <std::size_t N>
bool SameExactDoubleArr(const std::array<double, N>& a, const std::array<double, N>& b) noexcept {
    for (std::size_t i = 0u; i < N; ++i) {
        if (!std::isfinite(a[i]) || !std::isfinite(b[i]) || a[i] != b[i] || std::signbit(a[i]) != std::signbit(b[i])) { return false; }
    }
    return true;
}
bool SameObjectsExact(const std::vector<TeachingWorldObject>& a, const std::vector<TeachingWorldObject>& b) noexcept {
    if (a.size() != b.size()) { return false; }
    for (std::size_t i = 0u; i < a.size(); ++i) {
        if (a[i].object_id != b[i].object_id || a[i].frame_id != b[i].frame_id || a[i].obstacle_id != b[i].obstacle_id) { return false; }
    }
    return true;
}

}  // namespace

const char* ToString(TeachingWorldStatus status) noexcept {
    static const char* const kNames[] = {
        "OK", "WORLD_REQUIRED", "WORLD_EMPTY", "WORLD_STALE", "WORLD_REVISION_MISMATCH",
        "WORLD_PROVENANCE_INVALID", "WORLD_CLOCK_MISMATCH", "WORLD_GEOMETRY_MISMATCH",
        "WORLD_CALIBRATION_MISMATCH", "WORLD_REQUIRED_OBJECT_MISSING",
        "PARSE_ERROR", "SCHEMA_INVALID", "GEOMETRY_INVALID", "REFERENCE_INVALID"
    };
    const auto idx = static_cast<std::size_t>(status);
    return (idx < (sizeof(kNames) / sizeof(kNames[0]))) ? kNames[idx] : "UNKNOWN";
}

TeachingWorldStatus BuildVerifiedTeachingWorldSnapshot(
    std::string_view raw_semantic_world_json, uint64_t captured_monotonic_ns,
    const TeachingWorldValidationPolicy& policy, TeachingWorldHandle& out_world, std::string* out_detail) noexcept {
    try {
        out_world.reset();
        if (out_detail != nullptr) { out_detail->clear(); }
        TeachingWorldSnapshot snap{}; std::string detail_msg;
        const TeachingWorldStatus vst = detail::ParseAndValidateSemanticWorldJson(raw_semantic_world_json, captured_monotonic_ns, policy, snap, detail_msg);
        if (vst != TeachingWorldStatus::OK) { if (out_detail != nullptr) { *out_detail = std::move(detail_msg); } return vst; }

        const CollisionVerdict cv = ParseWorldSnapshotForPlanning(snap.canonical_snapshot_json, snap.collision_view);
        if (cv != CollisionVerdict::CLEAR || !snap.collision_view.valid || snap.collision_view.scene_revision != snap.revision ||
            snap.collision_view.ts_ns != snap.snapshot_ts_ns || snap.collision_view.obstacles_base.size() != snap.obstacles.size()) {
            if (out_detail != nullptr) { *out_detail = "collision_view_projection_failed"; }
            return TeachingWorldStatus::GEOMETRY_INVALID;
        }
        snap.world_sha256 = ComputeSha256Hex(snap.canonical_world_json.data(), snap.canonical_world_json.size());
        snap.snapshot_sha256 = ComputeSha256Hex(snap.canonical_snapshot_json.data(), snap.canonical_snapshot_json.size());
        snap.scene_geometry_hash = ComputeSceneGeometryHash(snap);
        if (!IsValidSha256Hex64(snap.world_sha256) || !IsValidSha256Hex64(snap.snapshot_sha256) || !IsValidSha256Hex64(snap.scene_geometry_hash)) {
            if (out_detail != nullptr) { *out_detail = "digest_computation_failed"; }
            return TeachingWorldStatus::PARSE_ERROR;
        }
        out_world = std::make_shared<const TeachingWorldSnapshot>(std::move(snap));
        return TeachingWorldStatus::OK;
    } catch (...) {
        out_world.reset();
        if (out_detail != nullptr) { try { *out_detail = "internal_builder_exception"; } catch (...) { out_detail->clear(); } }
        return TeachingWorldStatus::PARSE_ERROR;
    }
}

TeachingWorldStatus VerifyTeachingWorldHandle(const TeachingWorldHandle& world, const TeachingWorldRuntimeCheck& check) noexcept {
    if (!world) { return TeachingWorldStatus::WORLD_REQUIRED; }
    const auto& w = *world;
    if (!w.collision_view.valid || w.revision == 0ULL || w.calibration_revision == 0ULL || w.snapshot_ts_ns == 0ULL || w.captured_ns == 0ULL ||
        w.collision_view.scene_revision != w.revision || w.collision_view.ts_ns != w.snapshot_ts_ns || w.collision_view.obstacles_base.size() != w.obstacles.size() ||
        w.canonical_world_json.empty() || w.canonical_snapshot_json.empty() ||
        !IsValidSha256Hex64(w.world_sha256) || !IsValidSha256Hex64(w.snapshot_sha256) || !IsValidSha256Hex64(w.scene_geometry_hash))
        return TeachingWorldStatus::WORLD_REQUIRED;
    if (w.obstacles.empty() || w.collision_view.obstacles_base.empty()) return TeachingWorldStatus::WORLD_EMPTY;
    if (!IsSafeCatalogIdFast(w.world_id) || !IsSafeCatalogIdFast(w.producer) || !IsSafeCatalogIdFast(w.provenance_source_id) ||
        (w.world_kind != "sim" && w.world_kind != "static" && w.world_kind != "belief"))
        return TeachingWorldStatus::WORLD_PROVENANCE_INVALID;
    if ((w.clock_domain != "SIMULATION" && w.clock_domain != "MONOTONIC") || (w.world_kind == "sim") != (w.clock_domain == "SIMULATION"))
        return TeachingWorldStatus::WORLD_CLOCK_MISMATCH;
    const bool bad_opt_conf = w.has_provenance_confidence
        ? (!std::isfinite(w.provenance_confidence) || IsNegZero(w.provenance_confidence) || w.provenance_confidence < 0.0 || w.provenance_confidence > 1.0)
        : (w.provenance_confidence != 0.0 || IsNegZero(w.provenance_confidence));
    const bool bad_opt_sha = !w.provenance_model_sha256.empty() && !IsValidSha256Hex64(w.provenance_model_sha256);
    if (bad_opt_conf || bad_opt_sha ||
        (w.provenance_source != "SIM_FIXTURE" && w.provenance_source != "CAD" && w.provenance_source != "CALIBRATED_SCAN") ||
        (w.provenance_source == "SIM_FIXTURE" && w.world_kind != "sim") ||
        (w.provenance_source == "CAD" && w.world_kind == "belief") ||
        (w.provenance_source == "CALIBRATED_SCAN" && (w.world_kind != "belief" || !w.has_provenance_confidence || w.provenance_model_sha256.empty())))
        return TeachingWorldStatus::WORLD_PROVENANCE_INVALID;
    if (check.require_sim_phase1 && w.world_kind != "sim") return TeachingWorldStatus::WORLD_PROVENANCE_INVALID;
    if (w.clock_domain == "MONOTONIC") {
        if (w.world_kind == "belief") {
            if (check.max_age_ns == 0ULL || check.now_monotonic_ns == 0ULL || check.now_monotonic_ns < w.captured_ns || (check.now_monotonic_ns - w.captured_ns) > check.max_age_ns)
                return TeachingWorldStatus::WORLD_STALE;
        } else {
            if (check.now_monotonic_ns != 0ULL && check.now_monotonic_ns < w.captured_ns) return TeachingWorldStatus::WORLD_STALE;
            if (check.max_age_ns > 0ULL && (check.now_monotonic_ns == 0ULL || (check.now_monotonic_ns - w.captured_ns) > check.max_age_ns))
                return TeachingWorldStatus::WORLD_STALE;
        }
    }
    if (!check.expected_world_id.empty() && w.world_id != check.expected_world_id) return TeachingWorldStatus::WORLD_PROVENANCE_INVALID;
    if (check.expected_revision != 0ULL && w.revision != check.expected_revision) return TeachingWorldStatus::WORLD_REVISION_MISMATCH;
    if (check.expected_calibration_revision != 0ULL && w.calibration_revision != check.expected_calibration_revision) return TeachingWorldStatus::WORLD_CALIBRATION_MISMATCH;
    if ((!check.expected_scene_geometry_hash.empty() && w.scene_geometry_hash != check.expected_scene_geometry_hash) ||
        (!check.expected_snapshot_sha256.empty() && w.snapshot_sha256 != check.expected_snapshot_sha256) ||
        (!check.expected_world_sha256.empty() && w.world_sha256 != check.expected_world_sha256))
        return TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH;
    if (w.workpieces.empty() || w.seams.empty() || (check.require_fixture && w.fixtures.empty()) || (check.require_clamp && w.clamps.empty()))
        return TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING;
    for (const auto& req_id : check.required_object_ids)
        if (req_id.empty() || !HasTeachingWorldObject(w, req_id)) return TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING;
    return TeachingWorldStatus::OK;
}

bool VerifyTeachingWorldDigestIntegrity(const TeachingWorldSnapshot& world) noexcept {
    try {
        if (world.canonical_world_json.empty() || world.canonical_snapshot_json.empty() || !world.collision_view.valid || world.captured_ns == 0ULL ||
            !IsValidSha256Hex64(world.world_sha256) || !IsValidSha256Hex64(world.snapshot_sha256) || !IsValidSha256Hex64(world.scene_geometry_hash))
            return false;
        if (ComputeSha256Hex(world.canonical_world_json.data(), world.canonical_world_json.size()) != world.world_sha256 ||
            ComputeSha256Hex(world.canonical_snapshot_json.data(), world.canonical_snapshot_json.size()) != world.snapshot_sha256 ||
            ComputeSceneGeometryHash(world) != world.scene_geometry_hash)
            return false;
        TeachingWorldValidationPolicy any_pol{}; any_pol.require_sim_phase1 = false; any_pol.min_scan_confidence = 0.0;
        TeachingWorldSnapshot re{}; std::string det;
        if (detail::ParseAndValidateSemanticWorldJson(world.canonical_world_json, world.captured_ns, any_pol, re, det) != TeachingWorldStatus::OK) return false;
        if (re.canonical_world_json != world.canonical_world_json || re.canonical_snapshot_json != world.canonical_snapshot_json ||
            re.world_id != world.world_id || re.world_kind != world.world_kind || re.clock_domain != world.clock_domain || re.producer != world.producer ||
            re.provenance_source != world.provenance_source || re.provenance_source_id != world.provenance_source_id ||
            re.provenance_model_sha256 != world.provenance_model_sha256 || re.has_provenance_confidence != world.has_provenance_confidence ||
            !SameCleanDouble(re.provenance_confidence, world.provenance_confidence) || re.revision != world.revision ||
            re.calibration_revision != world.calibration_revision || re.snapshot_ts_ns != world.snapshot_ts_ns ||
            ComputeSceneGeometryHash(re) != world.scene_geometry_hash)
            return false;
        if (re.frames.size() != world.frames.size() || re.obstacles.size() != world.obstacles.size() || re.seams.size() != world.seams.size() ||
            !SameObjectsExact(re.workpieces, world.workpieces) || !SameObjectsExact(re.fixtures, world.fixtures) || !SameObjectsExact(re.clamps, world.clamps))
            return false;
        for (std::size_t i = 0u; i < re.frames.size(); ++i) {
            if (re.frames[i].frame_id != world.frames[i].frame_id || re.frames[i].parent_id != world.frames[i].parent_id ||
                !SameCleanArr(re.frames[i].transform_parent_to_frame, world.frames[i].transform_parent_to_frame)) return false;
        }
        for (std::size_t i = 0u; i < re.obstacles.size(); ++i) {
            const auto& a = re.obstacles[i]; const auto& b = world.obstacles[i];
            if (a.obstacle_id != b.obstacle_id || a.frame_id != b.frame_id || a.kind != b.kind ||
                !SameCleanArr(a.center_mm, b.center_mm) || !SameCleanArr(a.half_extents_mm, b.half_extents_mm) || !SameCleanArr(a.quat_wxyz, b.quat_wxyz)) return false;
        }
        for (std::size_t i = 0u; i < re.seams.size(); ++i) {
            const auto& a = re.seams[i]; const auto& b = world.seams[i];
            if (a.seam_id != b.seam_id || a.workpiece_id != b.workpiece_id || a.frame_id != b.frame_id || a.path_ref != b.path_ref ||
                a.entry_pose_ref != b.entry_pose_ref || a.exit_pose_ref != b.exit_pose_ref || a.approved_recipe_ids != b.approved_recipe_ids) return false;
        }
        ValidatedSceneView cv{};
        if (ParseWorldSnapshotForPlanning(re.canonical_snapshot_json, cv) != CollisionVerdict::CLEAR || !cv.valid ||
            cv.ts_ns != world.collision_view.ts_ns || cv.scene_revision != world.collision_view.scene_revision ||
            cv.obstacles_base.size() != world.collision_view.obstacles_base.size())
            return false;
        for (std::size_t i = 0u; i < cv.obstacles_base.size(); ++i) {
            const auto& a = cv.obstacles_base[i]; const auto& b = world.collision_view.obstacles_base[i];
            if (a.obstacle_id != b.obstacle_id || a.kind != b.kind || !SameExactDoubleArr(a.center_base_mm, b.center_base_mm) ||
                !SameExactDoubleArr(a.half_extents_mm, b.half_extents_mm) || !SameExactDoubleArr(a.rot_base_from_local, b.rot_base_from_local)) return false;
        }
        return true;
    } catch (...) { return false; }
}

bool HasTeachingWorldObject(const TeachingWorldSnapshot& world, std::string_view object_id) noexcept {
    return HasInList(world.workpieces, object_id) || HasInList(world.fixtures, object_id) || HasInList(world.clamps, object_id);
}

const TeachingWorldSeam* FindTeachingWorldSeam(const TeachingWorldSnapshot& world, std::string_view seam_id) noexcept {
    for (const auto& sm : world.seams) { if (sm.seam_id == seam_id) { return &sm; } }
    return nullptr;
}

}  // namespace robotcontroller::planning
