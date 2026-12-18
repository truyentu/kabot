#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/BurstProgramAndIoIpcModule.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"

namespace robotcontroller::ipc {
namespace {
bool ReqSlot(const nlohmann::json& j, int& out) noexcept { uint64_t s = 0; return V11ReqU64(j, "slot", s) && s >= 1ULL && s <= 99ULL && (out = static_cast<int>(s), true); }
bool OptU64(const nlohmann::json& j, const char* k, uint64_t d, uint64_t& o) noexcept { return (j.find(k) == j.end()) ? (o = d, true) : V11ReqU64(j, k, o); }
bool CheckCas(const nlohmann::json& p, uint64_t cur_rev, IpcErrorCode& ec, const char*& det) noexcept {
    if (!p.contains("expected_revision")) return true;
    uint64_t er = 0; if (!V11ReqU64(p, "expected_revision", er)) { ec = IpcErrorCode::INVALID_PAYLOAD; det = "invalid_expected_revision"; return false; }
    return (er == cur_rev) || (ec = IpcErrorCode::PREFLIGHT_STALE, det = "cas_revision_mismatch", false);
}
bool ParseWeavePat(const std::string& s, welding::WeavePattern& o) noexcept {
    static const char* const k[] = {"NONE", "TRIANGULAR", "SINUSOIDAL", "LINEAR", "CIRCULAR", "FIGURE8", "CRESCENT"};
    for (unsigned i = 0; i < 7u; ++i) if (s == k[i]) return (o = static_cast<welding::WeavePattern>(i), true);
    return false;
}
int PatToNabotType(welding::WeavePattern p) noexcept { return (p == welding::WeavePattern::NONE) ? 0 : ((p == welding::WeavePattern::SINUSOIDAL) ? 2 : 1); }
bool ParseOptLateralDir(const nlohmann::json& j, std::array<double, 3>& out) noexcept {
    const auto it = j.find("lateral_dir_base");
    if (it == j.end()) return true;
    if (!it->is_array() || it->size() != 3u) return false;
    std::array<double, 3> v{};
    for (std::size_t i = 0; i < 3u; ++i) {
        if (!(*it)[i].is_number()) return false;
        v[i] = (*it)[i].get<double>();
        if (!std::isfinite(v[i])) return false;
    }
    if (std::hypot(v[0], std::hypot(v[1], v[2])) <= 1.0e-6) return false;
    out = v;
    return true;
}
bool ValidWeaveParams(const welding::WeaveConfig& w) noexcept {
    if (!std::isfinite(w.amplitude_mm) || !std::isfinite(w.wavelength_mm) || !std::isfinite(w.figure8_ratio)) return false;
    if (w.amplitude_mm < 0.0 || w.amplitude_mm > 25.0 || w.wavelength_mm <= 0.0 || w.figure8_ratio < 0.0 || w.figure8_ratio > 1.0) return false;
    if (w.pattern != welding::WeavePattern::NONE && (w.amplitude_mm <= 0.0 || w.wavelength_mm < 2.0 || w.wavelength_mm > 500.0)) return false;
    return std::isfinite(w.lateral_dir_base[0]) && std::isfinite(w.lateral_dir_base[1]) && std::isfinite(w.lateral_dir_base[2]) &&
           std::hypot(w.lateral_dir_base[0], std::hypot(w.lateral_dir_base[1], w.lateral_dir_base[2])) > 1.0e-6;
}
bool ValidRecipeParams(const welding::WeldRecipe& r) noexcept {
    return r.wire_feed_mm_min > 0.0 && r.voltage_v > 0.0 && r.current_a > 0.0 && r.travel_speed_mm_s > 0.0 &&
           r.crater_wire_feed_mm_min >= 0.0 && r.crater_voltage_v >= 0.0;
}
nlohmann::json RecipeSlotJson(int s, const NabotRecipeSlot& e) {
    const auto& r = e.recipe;
    return {{"slot", s}, {"recipe_id", r.recipe_id}, {"default_weave_id", e.default_weave_id}, {"wire_feed_mm_min", r.wire_feed_mm_min}, {"voltage_v", r.voltage_v}, {"current_a", r.current_a}, {"travel_speed_mm_s", r.travel_speed_mm_s}, {"crater_wire_feed_mm_min", r.crater_wire_feed_mm_min}, {"crater_voltage_v", r.crater_voltage_v}, {"preflow_ns", r.preflow_ns}, {"ignition_timeout_ns", r.ignition_timeout_ns}, {"crater_fill_ns", r.crater_fill_ns}, {"postflow_ns", r.postflow_ns}, {"saved_revision", e.saved_revision}, {"deleted", e.deleted}};
}
nlohmann::json WeaveSlotJson(int s, const NabotWeaveSlot& e) {
    return {{"slot", s}, {"weave_id", e.weave_id}, {"weave_type", e.nabot_type}, {"pattern", welding::ToString(e.weave.pattern)}, {"amplitude_mm", e.weave.amplitude_mm}, {"wavelength_mm", e.weave.wavelength_mm}, {"lateral_dir_base", e.weave.lateral_dir_base}, {"figure8_ratio", e.weave.figure8_ratio}, {"saved_revision", e.saved_revision}, {"deleted", e.deleted}};
}
}  // namespace

const char* ToString(ControllerUserRole r) noexcept { return r == ControllerUserRole::ADMIN ? "ADMIN" : (r == ControllerUserRole::EXPERT ? "EXPERT" : "OPERATOR"); }
NabotWeldAndDiagIpcModule::NabotWeldAndDiagIpcModule(CellSharedContext& ctx) : ctx_(ctx) {}
bool NabotWeldAndDiagIpcModule::EnsureLoaded() noexcept { return disk_loaded_ ? !catalog_corrupt_ : ReloadFromDisk(); }
bool NabotWeldAndDiagIpcModule::HasActiveWeaveId(const std::string& wid, int exclude_slot) const noexcept {
    for (int s = 1; s <= 99; ++s) if (s != exclude_slot && weaves_[static_cast<std::size_t>(s)].populated && !weaves_[static_cast<std::size_t>(s)].deleted && weaves_[static_cast<std::size_t>(s)].weave_id == wid) return true;
    return false;
}
bool NabotWeldAndDiagIpcModule::IsWeaveReferencedByRecipe(const std::string& wid) const noexcept {
    if (wid.empty()) return false;
    for (int s = 1; s <= 99; ++s) if (recipes_[static_cast<std::size_t>(s)].populated && !recipes_[static_cast<std::size_t>(s)].deleted && recipes_[static_cast<std::size_t>(s)].default_weave_id == wid) return true;
    return false;
}
bool NabotWeldAndDiagIpcModule::ReloadFromDisk() noexcept try {
    disk_loaded_ = true; catalog_corrupt_ = false; recipes_ = {}; weaves_ = {}; recipe_cat_rev_ = weave_cat_rev_ = 0;
    const auto ndir = ctx_.ToolsRoot() / "nabot", rpath = ndir / "recipes_v1.json", wpath = ndir / "weaves_v1.json"; std::error_code ec;
    auto load_one = [&](const std::filesystem::path& fp, const char* sv, const char* key) {
        if (!std::filesystem::exists(fp, ec)) return !ec;
        std::string raw; if (!CellSharedContext::ReadFileUtf8(fp, raw)) return false;
        const auto j = nlohmann::json::parse(raw, nullptr, false);
        return !j.is_discarded() && j.is_object() && j.find("schema_version") != j.end() && j["schema_version"].is_string() && j["schema_version"] == sv && ImportNabotSnapshot({{key, j}});
    };
    return !(catalog_corrupt_ = !(load_one(wpath, "nabot-weaves/1.1", "weaves_doc") && load_one(rpath, "nabot-recipes/1.1", "recipes_doc")));
} catch (...) { recipes_ = {}; weaves_ = {}; return !(catalog_corrupt_ = true); }

bool NabotWeldAndDiagIpcModule::PersistRecipes() noexcept try {
    const uint64_t next_rev = recipe_cat_rev_ + 1ULL;
    nlohmann::json arr = nlohmann::json::array();
    for (int s = 1; s <= 99; ++s) if (recipes_[static_cast<std::size_t>(s)].populated) arr.push_back(RecipeSlotJson(s, recipes_[static_cast<std::size_t>(s)]));
    const nlohmann::json doc{{"schema_version", "nabot-recipes/1.1"}, {"revision", next_rev}, {"slots", std::move(arr)}};
    if (!CellSharedContext::WriteStagedFile(ctx_.ToolsRoot() / "nabot" / "recipes_v1.json", doc.dump(2), ctx_.IoNonceRef())) return false;
    recipe_cat_rev_ = next_rev;
    return true;
} catch (...) { return false; }
bool NabotWeldAndDiagIpcModule::PersistWeaves(bool bump_rev) noexcept try {
    const uint64_t next_rev = bump_rev ? (weave_cat_rev_ + 1ULL) : weave_cat_rev_;
    nlohmann::json arr = nlohmann::json::array();
    for (int s = 1; s <= 99; ++s) if (weaves_[static_cast<std::size_t>(s)].populated) arr.push_back(WeaveSlotJson(s, weaves_[static_cast<std::size_t>(s)]));
    const nlohmann::json doc{{"schema_version", "nabot-weaves/1.1"}, {"revision", next_rev}, {"slots", std::move(arr)}};
    if (!CellSharedContext::WriteStagedFile(ctx_.ToolsRoot() / "nabot" / "weaves_v1.json", doc.dump(2), ctx_.IoNonceRef())) return false;
    weave_cat_rev_ = next_rev;
    return true;
} catch (...) { return false; }
nlohmann::json NabotWeldAndDiagIpcModule::ExportNabotSnapshot() const {
    nlohmann::json rarr = nlohmann::json::array(), warr = nlohmann::json::array();
    for (int s = 1; s <= 99; ++s) if (recipes_[static_cast<std::size_t>(s)].populated) rarr.push_back(RecipeSlotJson(s, recipes_[static_cast<std::size_t>(s)]));
    for (int s = 1; s <= 99; ++s) if (weaves_[static_cast<std::size_t>(s)].populated) warr.push_back(WeaveSlotJson(s, weaves_[static_cast<std::size_t>(s)]));
    return {{"recipes_doc", {{"schema_version", "nabot-recipes/1.1"}, {"revision", recipe_cat_rev_}, {"slots", std::move(rarr)}}}, {"weaves_doc", {{"schema_version", "nabot-weaves/1.1"}, {"revision", weave_cat_rev_}, {"slots", std::move(warr)}}}};
}
bool NabotWeldAndDiagIpcModule::ImportNabotSnapshot(const nlohmann::json& snap) noexcept try {
    if (!snap.is_object()) return false;
    std::array<NabotWeaveSlot, 100> nw = weaves_; uint64_t wrev = weave_cat_rev_;
    if (snap.contains("weaves_doc")) {
        const auto& wd = snap["weaves_doc"]; nw = {}; wrev = 0;
        if (!wd.is_object() || !V11ReqU64(wd, "revision", wrev) || !wd.contains("slots") || !wd["slots"].is_array()) return false;
        for (const auto& js : wd["slots"]) {
            int sl = 0; std::string ps; uint64_t wt = 0; NabotWeaveSlot e{}; e.populated = true;
            if (!js.is_object() || !ReqSlot(js, sl) || !V11ReqStr(js, "weave_id", e.weave_id) || !IsSafeIpcId(e.weave_id) || !V11ReqU64(js, "weave_type", wt) || wt > 2ULL || !V11ReqStr(js, "pattern", ps) || !ParseWeavePat(ps, e.weave.pattern) || !V11ReqFin(js, "amplitude_mm", e.weave.amplitude_mm) || !V11ReqFin(js, "wavelength_mm", e.weave.wavelength_mm) || !V11ReqFin(js, "figure8_ratio", e.weave.figure8_ratio) || !ParseOptLateralDir(js, e.weave.lateral_dir_base) || !V11ReqU64(js, "saved_revision", e.saved_revision) || !V11ReqBool(js, "deleted", e.deleted)) return false;
            if (!e.deleted && !ValidWeaveParams(e.weave)) return false;
            if (!e.deleted) for (int k = 1; k <= 99; ++k) if (k != sl && nw[static_cast<std::size_t>(k)].populated && !nw[static_cast<std::size_t>(k)].deleted && nw[static_cast<std::size_t>(k)].weave_id == e.weave_id) return false;
            e.nabot_type = static_cast<int>(wt); nw[static_cast<std::size_t>(sl)] = std::move(e);
        }
    }
    std::array<NabotRecipeSlot, 100> nr = recipes_; uint64_t rrev = recipe_cat_rev_;
    if (snap.contains("recipes_doc")) {
        const auto& rd = snap["recipes_doc"]; nr = {}; rrev = 0;
        if (!rd.is_object() || !V11ReqU64(rd, "revision", rrev) || !rd.contains("slots") || !rd["slots"].is_array()) return false;
        for (const auto& js : rd["slots"]) {
            int sl = 0; NabotRecipeSlot e{}; e.populated = true;
            if (!js.is_object() || !ReqSlot(js, sl) || !V11ReqStr(js, "recipe_id", e.recipe.recipe_id) || !IsSafeIpcId(e.recipe.recipe_id) || !V11OptStr(js, "default_weave_id", "", e.default_weave_id) || !V11ReqFin(js, "wire_feed_mm_min", e.recipe.wire_feed_mm_min) || !V11ReqFin(js, "voltage_v", e.recipe.voltage_v) || !V11ReqFin(js, "current_a", e.recipe.current_a) || !V11ReqFin(js, "travel_speed_mm_s", e.recipe.travel_speed_mm_s) || !V11OptFin(js, "crater_wire_feed_mm_min", 0.0, e.recipe.crater_wire_feed_mm_min) || !V11OptFin(js, "crater_voltage_v", 0.0, e.recipe.crater_voltage_v) || !OptU64(js, "preflow_ns", 50000000ULL, e.recipe.preflow_ns) || !OptU64(js, "ignition_timeout_ns", 100000000ULL, e.recipe.ignition_timeout_ns) || !OptU64(js, "crater_fill_ns", 0ULL, e.recipe.crater_fill_ns) || !OptU64(js, "postflow_ns", 60000000ULL, e.recipe.postflow_ns) || !V11ReqU64(js, "saved_revision", e.saved_revision) || !V11ReqBool(js, "deleted", e.deleted)) return false;
            if (!e.deleted && (!ValidRecipeParams(e.recipe) || (ctx_.runner.IsConfigured() && welding::ValidateWeldRecipe(e.recipe, ctx_.runner.Package().safety) != welding::WeldStatus::OK))) return false;
            if (!e.deleted && !e.default_weave_id.empty()) {
                if (!IsSafeIpcId(e.default_weave_id)) return false;
                bool w_ok = false; for (int k = 1; k <= 99; ++k) if (nw[static_cast<std::size_t>(k)].populated && !nw[static_cast<std::size_t>(k)].deleted && nw[static_cast<std::size_t>(k)].weave_id == e.default_weave_id) { w_ok = true; break; }
                if (!w_ok) return false;
            }
            nr[static_cast<std::size_t>(sl)] = std::move(e);
        }
    }
    weaves_ = std::move(nw); weave_cat_rev_ = wrev; recipes_ = std::move(nr); recipe_cat_rev_ = rrev; return true;
} catch (...) { return false; }

bool NabotWeldAndDiagIpcModule::ResolveBurstRecipe(const std::string& key, welding::WeldRecipe& out) noexcept {
    if (!EnsureLoaded()) return false;
    std::string k = key; if (!k.empty() && (k[0] == '#' || k[0] == 'R' || k[0] == 'r')) k.erase(k.begin());
    int num = 0; bool all_dig = !k.empty() && k.size() <= 2u;
    for (char c : k) if (c < '0' || c > '9') { all_dig = false; break; } else num = num * 10 + (c - '0');
    if (all_dig && num >= 1 && num <= 99) { const auto& sl = recipes_[static_cast<std::size_t>(num)]; return sl.populated && !sl.deleted && (out = sl.recipe, true); }
    for (int s = 1; s <= 99; ++s) { const auto& sl = recipes_[static_cast<std::size_t>(s)]; if (sl.populated && !sl.deleted && sl.recipe.recipe_id == key) return (out = sl.recipe, true); }
    return ctx_.weld != nullptr && ctx_.weld->ProcessController().IsRecipeConfigured() && (key.empty() || key == "mig_steel_default" || key == ctx_.weld->ProcessController().ActiveRecipe().recipe_id) && (out = ctx_.weld->ProcessController().ActiveRecipe(), true);
}

bool NabotWeldAndDiagIpcModule::ResolveWeaveForRecipe(const std::string& key, welding::WeaveConfig& out) noexcept try {
    if (!EnsureLoaded()) return false;
    std::string wid;
    std::string k = key; if (!k.empty() && (k[0] == '#' || k[0] == 'R' || k[0] == 'r')) k.erase(k.begin());
    int num = 0; bool all_dig = !k.empty() && k.size() <= 2u;
    for (char c : k) if (c < '0' || c > '9') { all_dig = false; break; } else num = num * 10 + (c - '0');
    if (all_dig && num >= 1 && num <= 99) {
        const auto& sl = recipes_[static_cast<std::size_t>(num)];
        if (sl.populated && !sl.deleted) wid = sl.default_weave_id;
    } else {
        for (int s = 1; s <= 99; ++s) {
            const auto& sl = recipes_[static_cast<std::size_t>(s)];
            if (sl.populated && !sl.deleted && sl.recipe.recipe_id == key) { wid = sl.default_weave_id; break; }
        }
    }
    if (wid.empty()) return false;
    for (int s = 1; s <= 99; ++s) {
        const auto& w = weaves_[static_cast<std::size_t>(s)];
        if (w.populated && !w.deleted && w.weave_id == wid) { out = w.weave; return true; }
    }
    return false;
} catch (...) { return false; }

bool NabotWeldAndDiagIpcModule::TryInterceptPre(const IpcEnvelope& req, const std::string&, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    const auto& t = req.type; const auto& cid = req.correlation_id;
    if (t != "WELD_ARC_STOP" && t != "GET_WELD_STATE" && t != "WELD_ARC_START" && t != "SET_WELD_RECIPE" && t != "WEAVE_CONFIG") return false;
    auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {kIpcSchemaV10, "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
    auto ok_env = [&](const char* tp, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {kIpcSchemaV10, tp, cid, ts_ms, std::move(body)}; return true; };
    try {
        auto& orch = ctx_.Orchestrator(); const auto sn = orch.Snapshot();
        const bool weld_busy = sn.arc_enable_cmd || sn.postflow_gas_active || sn.weld_state != welding::WeldState::IDLE;
        const bool burst_owned = (sn.state != exec::OrchestratorState::IDLE || weld_busy || sn.paused_in_seam) && ctx_.jobs.State() == jobs::JobState::EMPTY;
        if (!burst_owned) return false;
        auto make_burst_weld_state = [&](const exec::OrchestratorSnapshot& s) {
            const auto& r = orch.ActiveRecipe();
            const char* ws = (s.weld_state != welding::WeldState::IDLE) ? welding::ToString(s.weld_state) : (s.state == exec::OrchestratorState::FAULTED ? "FAULT_LATCHED" : "IDLE");
            const std::string fc = (s.weld_fault_code != welding::WeldFaultCode::NONE) ? welding::ToString(s.weld_fault_code) : (s.fault_code.empty() ? "NONE" : s.fault_code);
            const bool gas_cmd = !s.dry_run && (s.weld_state == welding::WeldState::PREFLOW || s.arc_enable_cmd || s.postflow_gas_active);
            const bool arc_live = !s.dry_run && (s.weld_state == welding::WeldState::ARC_ACTIVE || s.weld_state == welding::WeldState::CRATER_FILL);
            const bool is_cr = (s.weld_state == welding::WeldState::CRATER_FILL);
            return nlohmann::json{
                {"configured", ctx_.runner.IsConfigured()}, {"recipe_configured", !r.recipe_id.empty()}, {"recipe_id", r.recipe_id},
                {"weld_state", ws}, {"fault_code", fc},
                {"arc_cmd", s.arc_enable_cmd}, {"arc_on", arc_live},
                {"gas_valve_cmd", gas_cmd}, {"dry_run", s.dry_run},
                {"orchestrator_owned", true}, {"paused_in_seam", s.paused_in_seam}, {"job_id", s.program_id},
                {"requested", {{"wire_feed_mm_min", s.arc_enable_cmd ? (is_cr ? r.crater_wire_feed_mm_min : r.wire_feed_mm_min) : 0.0},
                               {"voltage_v", s.arc_enable_cmd ? (is_cr ? r.crater_voltage_v : r.voltage_v) : 0.0},
                               {"current_a", s.arc_enable_cmd ? (is_cr ? r.current_a * 0.7 : r.current_a) : 0.0},
                               {"travel_speed_mm_s", (s.arc_enable_cmd || s.weld_state == welding::WeldState::PREFLOW) ? r.travel_speed_mm_s : 0.0}}}
            };
        };
        if (t == "WELD_ARC_STOP") {
            (void)orch.RequestArcStopSafe(false);
            return ok_env("WELD_STATE", make_burst_weld_state(orch.Snapshot()));
        }
        if (t == "GET_WELD_STATE") {
            if (!weld_busy && !sn.paused_in_seam && !ctx_.IsBurstSteppingActive()) return false;
            return ok_env("WELD_STATE", make_burst_weld_state(sn));
        }
        if (ctx_.IsBurstSteppingActive() || sn.state == exec::OrchestratorState::PAUSED || sn.paused_in_seam || weld_busy)
            return fail(IpcErrorCode::BUSY, "burst_program_active");
        return false;
    } catch (...) { return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_payload_type"); }
}

bool NabotWeldAndDiagIpcModule::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    const auto& t = req.type; const auto& p = req.payload; const auto& cid = req.correlation_id;
    const bool is_b3 = t == "WELD_RECIPE_CATALOG_LIST" || t == "WELD_RECIPE_CATALOG_GET" || t == "WELD_RECIPE_CATALOG_UPSERT" || t == "WELD_RECIPE_CATALOG_DELETE" || t == "WELD_WEAVE_CATALOG_LIST" || t == "WELD_WEAVE_CATALOG_GET" || t == "WELD_WEAVE_CATALOG_UPSERT" || t == "WELD_WEAVE_CATALOG_DELETE" || t == "WELD_SET_DRY_RUN" || t == "WELD_ACK_INTERRUPT";
    const bool is_b4 = t == "GET_CALLER_STACK" || t == "GET_INTERRUPT_TABLE" || t == "GET_DIGITAL_IO_BANK" || t == "SET_DIGITAL_OUTPUT_SAFE" || t == "AUTH_SWITCH_USER_ROLE" || t == "CREATE_CONTROLLER_BACKUP" || t == "RESTORE_CONTROLLER_BACKUP";
    if (!is_b3 && !is_b4) return false;
    auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {kIpcSchemaV10, "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
    auto ok_env = [&](const char* tp, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {kIpcSchemaV10, tp, cid, ts_ms, std::move(body)}; return true; };
    try {
    const bool need_cat = (is_b3 && t != "WELD_SET_DRY_RUN" && t != "WELD_ACK_INTERRUPT") || t == "CREATE_CONTROLLER_BACKUP" || t == "RESTORE_CONTROLLER_BACKUP";
    if (need_cat && !EnsureLoaded()) return fail(IpcErrorCode::IO_ERROR, "corrupt_nabot_catalog");
    auto& orch = ctx_.Orchestrator(); const auto sn = orch.Snapshot();
    const bool cell_busy = ctx_.runner.State() != jobs::RunnerState::IDLE || V11ActiveJob(ctx_.jobs.State()) || (ctx_.Positioner() && ctx_.Positioner()->IsRtcpJobActive()) || (ctx_.weld && ctx_.weld->ProcessController().State() != welding::WeldState::IDLE) || ctx_.IsBurstSteppingActive();
    IpcErrorCode cas_ec = IpcErrorCode::NONE; const char* cas_det = "";

    if (t == "WELD_RECIPE_CATALOG_LIST" || t == "WELD_WEAVE_CATALOG_LIST") {
        bool inc_del = false; if (!V11OptBool(p, "include_deleted", false, inc_del)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_list_args");
        nlohmann::json arr = nlohmann::json::array(); const bool is_r = (t == "WELD_RECIPE_CATALOG_LIST");
        for (int s = 1; s <= 99; ++s) if (is_r ? (recipes_[static_cast<std::size_t>(s)].populated && (inc_del || !recipes_[static_cast<std::size_t>(s)].deleted)) : (weaves_[static_cast<std::size_t>(s)].populated && (inc_del || !weaves_[static_cast<std::size_t>(s)].deleted))) arr.push_back(is_r ? RecipeSlotJson(s, recipes_[static_cast<std::size_t>(s)]) : WeaveSlotJson(s, weaves_[static_cast<std::size_t>(s)]));
        return is_r ? ok_env("WELD_RECIPE_CATALOG", {{"revision", recipe_cat_rev_}, {"recipes", std::move(arr)}}) : ok_env("WELD_WEAVE_CATALOG", {{"revision", weave_cat_rev_}, {"weaves", std::move(arr)}});
    }
    if (t == "WELD_RECIPE_CATALOG_GET" || t == "WELD_WEAVE_CATALOG_GET") {
        int sl = 0; if (!ReqSlot(p, sl)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_slot_1_to_99");
        if (t == "WELD_RECIPE_CATALOG_GET") { const auto& e = recipes_[static_cast<std::size_t>(sl)]; return (e.populated && !e.deleted) ? ok_env("WELD_RECIPE_ENTRY", RecipeSlotJson(sl, e)) : fail(IpcErrorCode::INVALID_PAYLOAD, "recipe_slot_not_found"); }
        const auto& e = weaves_[static_cast<std::size_t>(sl)]; return (e.populated && !e.deleted) ? ok_env("WELD_WEAVE_ENTRY", WeaveSlotJson(sl, e)) : fail(IpcErrorCode::INVALID_PAYLOAD, "weave_slot_not_found");
    }
    if (t == "WELD_RECIPE_CATALOG_UPSERT") {
        int sl = 0; bool act = false; std::string def_wid;
        if (!ReqSlot(p, sl) || !V11OptBool(p, "activate", false, act) || !V11OptStr(p, "default_weave_id", "", def_wid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_recipe_upsert_args");
        auto& cur = recipes_[static_cast<std::size_t>(sl)]; if (!CheckCas(p, cur.saved_revision, cas_ec, cas_det)) return fail(cas_ec, cas_det);
        if (!def_wid.empty()) { if (!IsSafeIpcId(def_wid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_default_weave_id"); if (!HasActiveWeaveId(def_wid)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "unknown_default_weave_id"); }
        welding::WeldRecipe r{};
        double wire_m = 0.0;
        const bool has_wf = p.contains("wire_feed_mm_min") ? V11ReqFin(p, "wire_feed_mm_min", r.wire_feed_mm_min)
                                                           : (V11ReqFin(p, "wire_speed_m_min", wire_m) && (r.wire_feed_mm_min = wire_m * 1000.0, true));
        if (!V11OptStr(p, "recipe_id", "nabot_r" + std::to_string(sl), r.recipe_id) || !IsSafeIpcId(r.recipe_id) || !has_wf ||
            !V11ReqFin(p, "voltage_v", r.voltage_v) || !V11ReqFin(p, "current_a", r.current_a) || !V11ReqFin(p, "travel_speed_mm_s", r.travel_speed_mm_s) ||
            !V11OptFin(p, "crater_wire_feed_mm_min", 0.0, r.crater_wire_feed_mm_min) || !V11OptFin(p, "crater_voltage_v", 0.0, r.crater_voltage_v) ||
            r.wire_feed_mm_min <= 0.0 || r.voltage_v <= 0.0 || r.current_a <= 0.0 || r.travel_speed_mm_s <= 0.0 || r.crater_wire_feed_mm_min < 0.0 || r.crater_voltage_v < 0.0)
            return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_recipe_parameters");
        if (p.contains("preflow_ms")) { uint64_t ms = 0; if (!V11ReqU64(p, "preflow_ms", ms) || ms > 10000ULL) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_preflow_ms"); r.preflow_ns = ms * 1000000ULL; }
        if (p.contains("postflow_ms")) { uint64_t ms = 0; if (!V11ReqU64(p, "postflow_ms", ms) || ms > 30000ULL) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_postflow_ms"); r.postflow_ns = ms * 1000000ULL; }
        if (act && !ctx_.runner.IsConfigured()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (ctx_.runner.IsConfigured()) {
            if (const auto vs = welding::ValidateWeldRecipe(r, ctx_.runner.Package().safety); vs != welding::WeldStatus::OK) return fail(vs == welding::WeldStatus::SAFETY_LIMIT_EXCEEDED ? IpcErrorCode::PREFLIGHT_FAILED : IpcErrorCode::INVALID_PAYLOAD, welding::ToString(vs));
            if (act && cell_busy) return fail(IpcErrorCode::BUSY, "weld_busy");
        }
        auto prev = cur; cur.recipe = r; cur.default_weave_id = std::move(def_wid); cur.populated = true; cur.deleted = false; ++cur.saved_revision;
        if (!PersistRecipes()) { cur = std::move(prev); return fail(IpcErrorCode::IO_ERROR, "recipe_persist_failed"); }
        if (act && ctx_.weld != nullptr && ctx_.weld->ProcessController().ConfigureRecipe(cur.recipe, ctx_.runner.Package().safety) != welding::WeldStatus::OK) {
            cur = std::move(prev); (void)PersistRecipes(); return fail(IpcErrorCode::PREFLIGHT_FAILED, "activate_recipe_failed");
        }
        return ok_env("WELD_RECIPE_UPSERTED", RecipeSlotJson(sl, cur));
    }
    if (t == "WELD_RECIPE_CATALOG_DELETE" || t == "WELD_WEAVE_CATALOG_DELETE") {
        int sl = 0; if (!ReqSlot(p, sl)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_slot_1_to_99");
        if (t == "WELD_RECIPE_CATALOG_DELETE") {
            auto& cur = recipes_[static_cast<std::size_t>(sl)]; if (!cur.populated || cur.deleted) return fail(IpcErrorCode::INVALID_PAYLOAD, "recipe_slot_not_found");
            if (!CheckCas(p, cur.saved_revision, cas_ec, cas_det)) return fail(cas_ec, cas_det);
            const bool ctrl_active = (ctx_.weld != nullptr && ctx_.weld->ProcessController().IsRecipeConfigured() &&
                                      ctx_.weld->ProcessController().ActiveRecipe().recipe_id == cur.recipe.recipe_id);
            const bool orch_in_use = (cell_busy || sn.state == exec::OrchestratorState::PAUSED || sn.paused_in_seam) &&
                                     (sn.arc_enable_cmd || sn.paused_in_seam || orch.ActiveRecipe().recipe_id == cur.recipe.recipe_id);
            if (ctrl_active || orch_in_use) return fail(IpcErrorCode::BUSY, "cannot_delete_active_recipe");
            auto prev = cur; cur.deleted = true; ++cur.saved_revision;
            if (!PersistRecipes()) { cur = std::move(prev); return fail(IpcErrorCode::IO_ERROR, "recipe_tombstone_failed"); }
            return ok_env("WELD_RECIPE_DELETED", {{"slot", sl}, {"deleted", true}, {"saved_revision", cur.saved_revision}});
        }
        auto& cur = weaves_[static_cast<std::size_t>(sl)]; if (!cur.populated || cur.deleted) return fail(IpcErrorCode::INVALID_PAYLOAD, "weave_slot_not_found");
        if (!CheckCas(p, cur.saved_revision, cas_ec, cas_det)) return fail(cas_ec, cas_det);
        if (IsWeaveReferencedByRecipe(cur.weave_id)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "weave_referenced_by_recipe");
        auto prev = cur; cur.deleted = true; ++cur.saved_revision;
        if (!PersistWeaves()) { cur = std::move(prev); return fail(IpcErrorCode::IO_ERROR, "weave_tombstone_failed"); }
        return ok_env("WELD_WEAVE_DELETED", {{"slot", sl}, {"deleted", true}, {"saved_revision", cur.saved_revision}});
    }
    if (t == "WELD_WEAVE_CATALOG_UPSERT") {
        int sl = 0; bool act = false; if (!ReqSlot(p, sl) || !V11OptBool(p, "activate", false, act)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_weave_upsert_args");
        auto& cur = weaves_[static_cast<std::size_t>(sl)]; if (!CheckCas(p, cur.saved_revision, cas_ec, cas_det)) return fail(cas_ec, cas_det);
        std::string wid; welding::WeaveConfig wv{}; int ntype = 0;
        if (!V11OptStr(p, "weave_id", "nabot_w" + std::to_string(sl), wid) || !IsSafeIpcId(wid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_weave_id");
        if (HasActiveWeaveId(wid, sl)) return fail(IpcErrorCode::INVALID_PAYLOAD, "duplicate_weave_id");
        if (cur.populated && !cur.deleted && cur.weave_id != wid && IsWeaveReferencedByRecipe(cur.weave_id)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "weave_referenced_by_recipe");
        if (p.contains("weave_type")) { uint64_t wt = 0; if (!V11ReqU64(p, "weave_type", wt) || wt > 2ULL) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_nabot_weave_type_0_1_2"); ntype = static_cast<int>(wt); wv.pattern = (wt == 0ULL) ? welding::WeavePattern::NONE : ((wt == 1ULL) ? welding::WeavePattern::TRIANGULAR : welding::WeavePattern::SINUSOIDAL); }
        if (p.contains("pattern")) {
            std::string ps; if (!V11ReqStr(p, "pattern", ps) || !ParseWeavePat(ps, wv.pattern)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_weave_pattern");
            if (p.contains("weave_type") && PatToNabotType(wv.pattern) != ntype) return fail(IpcErrorCode::INVALID_PAYLOAD, "weave_type_pattern_mismatch");
            ntype = PatToNabotType(wv.pattern);
        }
        if (!V11OptFin(p, "amplitude_mm", wv.pattern == welding::WeavePattern::NONE ? 0.0 : 1.5, wv.amplitude_mm) || !V11OptFin(p, "wavelength_mm", 10.0, wv.wavelength_mm) || !V11OptFin(p, "figure8_ratio", 0.5, wv.figure8_ratio) || !ParseOptLateralDir(p, wv.lateral_dir_base) || !ValidWeaveParams(wv)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_weave_parameters");
        if (act) {
            if (!ctx_.runner.IsConfigured() || active_model_id.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
            if (ctx_.weld == nullptr) return fail(IpcErrorCode::NOT_READY, "weld_coordinator_unavailable");
            if (ctx_.weld->IsD3LogFaulted()) return fail(IpcErrorCode::LOG_ERROR, "weld_log_faulted");
            if (ctx_.runner.State() == jobs::RunnerState::IDLE) {
                if (const auto hw = ctx_.runner.StepCycle(); hw != jobs::MotionStatus::OK) {
                    SyncFaultLatchToJobs(ctx_.runner, ctx_.jobs);
                    return fail((hw == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::FAULT_LATCHED, jobs::ToString(hw));
                }
            }
            if (ctx_.runner.State() == jobs::RunnerState::FAULT_LATCHED || ctx_.weld->IsWeldFaultLatched()) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
            if (!ctx_.weld->ProcessController().IsRecipeConfigured()) return fail(IpcErrorCode::NOT_READY, "weld_recipe_not_configured");
            if (cell_busy || sn.state == exec::OrchestratorState::PAUSED || sn.paused_in_seam || sn.arc_enable_cmd) return fail(IpcErrorCode::BUSY, "weld_busy");
        }
        if (ctx_.runner.IsConfigured()) {
            const double ref_v = (ctx_.weld && ctx_.weld->ProcessController().IsRecipeConfigured()) ? ctx_.weld->ProcessController().ActiveRecipe().travel_speed_mm_s : 10.0;
            if (const auto vs = welding::ValidateWeaveConfig(wv, ref_v, ctx_.runner.Package().safety, false); vs != welding::WeldStatus::OK) return fail(vs == welding::WeldStatus::SAFETY_LIMIT_EXCEEDED ? IpcErrorCode::PREFLIGHT_FAILED : IpcErrorCode::INVALID_PAYLOAD, welding::ToString(vs));
        }
        auto prev = cur; const uint64_t prev_cat_rev = weave_cat_rev_;
        cur = {std::move(wid), ntype, wv, cur.saved_revision + 1ULL, true, false};
        if (!PersistWeaves()) { cur = std::move(prev); return fail(IpcErrorCode::IO_ERROR, "weave_persist_failed"); }
        if (act) {
            IpcErrorCode ae = IpcErrorCode::NONE; std::string ad;
            if (!ctx_.weld->ApplyWeaveConfig(cur.weave, cid, ae, ad)) {
                cur = std::move(prev); weave_cat_rev_ = prev_cat_rev;
                if (!PersistWeaves(false)) catalog_corrupt_ = true;
                return fail(ae, ad);
            }
        }
        return ok_env("WELD_WEAVE_UPSERTED", WeaveSlotJson(sl, cur));
    }
    if (t == "WELD_SET_DRY_RUN") {
        bool dry = false; if (!V11ReqBool(p, "dry_run", dry)) return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_dry_run_bool");
        if (ctx_.IsBurstSteppingActive() || sn.state == exec::OrchestratorState::PAUSED || sn.paused_in_seam || sn.arc_enable_cmd || sn.postflow_gas_active)
            return fail(IpcErrorCode::BUSY, "cannot_toggle_dry_run_while_active_or_paused");
        orch.SetDryRun(dry); return ok_env("WELD_DRY_RUN_UPDATED", {{"dry_run", orch.Snapshot().dry_run}});
    }
    if (t == "WELD_ACK_INTERRUPT") {
        bool ok_c = false, prep_ovl = false; if (!V11ReqBool(p, "operator_confirmed", ok_c) || !ok_c || !V11OptBool(p, "prepare_overlap_restart", false, prep_ovl)) return fail(IpcErrorCode::INVALID_PAYLOAD, "operator_confirmation_required");
        orch.AcknowledgeWeldInterrupt(prep_ovl); const auto nsn = orch.Snapshot();
        return ok_env("WELD_INTERRUPT_ACKED", {{"paused_in_seam", nsn.paused_in_seam}, {"weld_interrupt_acked", nsn.weld_interrupt_acked}, {"seam_overlap_restart_ready", nsn.seam_overlap_restart_ready}});
    }
    if (t == "GET_CALLER_STACK") {
        nlohmann::json arr = nlohmann::json::array(); for (const auto& f : orch.CallerStack()) arr.push_back({{"routine_name", f.routine_name}, {"block_pc", f.block_pc}, {"decl_depth", f.decl_depth}, {"is_isr", f.is_isr}, {"interrupted_burst", f.interrupted_burst}, {"span", CellSharedContext::SpanToJson(f.span)}});
        return ok_env("CALLER_STACK", {{"program_id", sn.program_id}, {"orchestrator_state", exec::ToString(sn.state)}, {"pc", sn.pc}, {"frames", std::move(arr)}});
    }
    if (t == "GET_INTERRUPT_TABLE") {
        nlohmann::json arr = nlohmann::json::array(); for (const auto& e : orch.InterruptTable()) arr.push_back({{"priority", e.priority}, {"in_pin", e.in_pin}, {"edge_val", e.edge_val}, {"armed", e.armed}, {"last_pin_level", e.last_pin_level}, {"decl_depth", e.decl_depth}, {"isr_subroutine", e.isr_subroutine}, {"decl_span", CellSharedContext::SpanToJson(e.decl_span)}});
        return ok_env("INTERRUPT_TABLE", {{"entries", std::move(arr)}});
    }
    if (t == "GET_DIGITAL_IO_BANK") {
        const uint64_t rout = orch.DigitalOutMask64(), sout = ctx_.SubmitOutValuesMask64(), sowned = ctx_.SubmitOwnedOutMask64();
        return ok_env("DIGITAL_IO_BANK", {{"digital_in_mask64", orch.DigitalInMask64()}, {"digital_out_mask64", (rout & ~sowned) | (sout & sowned)}, {"robot_out_mask64", rout}, {"submit_owned_out_mask64", sowned}, {"submit_out_values_mask64", sout}, {"submit_state", ctx_.SubmitStateStr()}});
    }
    if (t == "SET_DIGITAL_OUTPUT_SAFE") {
        uint64_t pin = 0; bool val = false; if (!V11ReqU64(p, "pin", pin) || pin < 1ULL || pin > 64ULL || !V11ReqBool(p, "value", val)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_digital_output_args");
        if (!ctx_.runner.IsConfigured()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (ctx_.runner.State() == jobs::RunnerState::FAULT_LATCHED) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (!jobs::AllowsManualDigitalOutput(ctx_.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "manual_t1_required_for_set_out");
        if (((ctx_.SubmitOwnedOutMask64() >> (pin - 1ULL)) & 1ULL) != 0ULL) return fail(IpcErrorCode::PREFLIGHT_FAILED, "submit_owned_output_pin");
        if (const auto os = orch.SetDigitalOutputSafe(static_cast<uint16_t>(pin), val); os != exec::OrchestratorStatus::OK) return fail(os == exec::OrchestratorStatus::MODE_FORBIDDEN ? IpcErrorCode::MODE_FORBIDDEN : IpcErrorCode::PREFLIGHT_FAILED, exec::ToString(os));
        return ok_env("DIGITAL_OUTPUT_UPDATED", {{"pin", pin}, {"value", val}, {"digital_out_mask64", (orch.DigitalOutMask64() & ~ctx_.SubmitOwnedOutMask64()) | (ctx_.SubmitOutValuesMask64() & ctx_.SubmitOwnedOutMask64())}});
    }
    if (t == "AUTH_SWITCH_USER_ROLE") {
        std::string rs, pc;
        struct PasscodeWiper { std::string& s; ~PasscodeWiper() noexcept { RoleAuthStore::WipeString(s); } } wipe{pc};
        if (!V11ReqStr(p, "role", rs) || !V11OptStr(p, "passcode", "", pc)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_role_or_passcode");
        if (rs == "OPERATOR") {
            user_role_ = ControllerUserRole::OPERATOR;
            return ok_env("USER_ROLE_SWITCHED", {{"user_role", ToString(user_role_)}, {"auth_source", ToString(RoleAuthSource::NONE)}});
        }
        AuthRole target = AuthRole::EXPERT;
        if (rs == "EXPERT") target = AuthRole::EXPERT;
        else if (rs == "ADMIN") target = AuthRole::ADMIN;
        else return fail(IpcErrorCode::INVALID_PAYLOAD, "unknown_user_role");
        RoleAuthSource auth_src = RoleAuthSource::NONE;
        const RoleAuthStatus st = auth_store_.VerifyRolePasscode(ctx_.ToolsRoot(), target, pc, auth_src);
        if (st == RoleAuthStatus::CONFIG_REQUIRED_MISSING) return fail(IpcErrorCode::PREFLIGHT_FAILED, "auth_config_required");
        if (st == RoleAuthStatus::CONFIG_CORRUPT) return fail(IpcErrorCode::PREFLIGHT_FAILED, "auth_config_corrupt");
        if (st != RoleAuthStatus::OK) return fail(IpcErrorCode::MODE_FORBIDDEN, "invalid_role_credentials");
        user_role_ = (target == AuthRole::ADMIN) ? ControllerUserRole::ADMIN : ControllerUserRole::EXPERT;
        return ok_env("USER_ROLE_SWITCHED", {{"user_role", ToString(user_role_)}, {"auth_source", ToString(auth_src)}});
    }
    if (t == "CREATE_CONTROLLER_BACKUP") {
        std::string bid; if (!V11OptStr(p, "backup_id", "backup_01", bid) || !IsSafeIpcId(bid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_backup_id");
        if (cell_busy) return fail(IpcErrorCode::BUSY, "cell_must_be_idle_for_backup");
        const auto bdir = ctx_.ToolsRoot() / "backups" / bid;
        const std::string snap_s = nlohmann::json{{"schema_version", "controller-backup-snapshot/1.1"}, {"programs", ctx_.BurstProgMod() ? ctx_.BurstProgMod()->ExportBackupSnapshot() : nlohmann::json::object()}, {"nabot", ExportNabotSnapshot()}}.dump(2);
        const std::string snap_sha = planning::ComputeSha256Hex(snap_s.data(), snap_s.size());
        const std::string man_s = nlohmann::json{{"schema_version", "controller-backup-manifest/1.1"}, {"backup_id", bid}, {"created_ts_ms", ts_ms}, {"snapshot_sha256", snap_sha}}.dump(2);
        const std::string man_sha = planning::ComputeSha256Hex(man_s.data(), man_s.size());
        if (!CellSharedContext::WriteStagedFile(bdir / "snapshot.json", snap_s, ctx_.IoNonceRef()) || !CellSharedContext::WriteStagedFile(bdir / "manifest.json", man_s, ctx_.IoNonceRef())) return fail(IpcErrorCode::IO_ERROR, "backup_write_failed");
        return ok_env("CONTROLLER_BACKUP_CREATED", {{"backup_id", bid}, {"snapshot_sha256", snap_sha}, {"manifest_sha256", man_sha}});
    }
    std::string bid; if (!V11ReqStr(p, "backup_id", bid) || !IsSafeIpcId(bid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_backup_id");
    if (user_role_ != ControllerUserRole::EXPERT && user_role_ != ControllerUserRole::ADMIN) return fail(IpcErrorCode::MODE_FORBIDDEN, "restore_requires_expert_or_admin");
    if (ctx_.runner.State() == jobs::RunnerState::FAULT_LATCHED) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
    if (ctx_.runner.Mode() != jobs::OperationMode::MANUAL_T1) return fail(IpcErrorCode::MODE_FORBIDDEN, "restore_requires_manual_t1");
    if (cell_busy || sn.state != exec::OrchestratorState::IDLE || sn.arc_enable_cmd) return fail(IpcErrorCode::BUSY, "restore_requires_cell_idle");
    const auto bdir = ctx_.ToolsRoot() / "backups" / bid; std::string man_raw, snap_raw;
    if (!CellSharedContext::ReadFileUtf8(bdir / "manifest.json", man_raw) || !CellSharedContext::ReadFileUtf8(bdir / "snapshot.json", snap_raw)) return fail(IpcErrorCode::IO_ERROR, "backup_not_found");
    if (p.contains("expected_manifest_sha256")) { std::string ems; if (!V11ReqStr(p, "expected_manifest_sha256", ems) || ems != planning::ComputeSha256Hex(man_raw.data(), man_raw.size())) return fail(IpcErrorCode::PREFLIGHT_FAILED, "manifest_sha256_mismatch"); }
    const auto mj = nlohmann::json::parse(man_raw, nullptr, false), sj = nlohmann::json::parse(snap_raw, nullptr, false);
    if (mj.is_discarded() || !mj.is_object() || !mj["schema_version"].is_string() || mj["schema_version"] != "controller-backup-manifest/1.1" || !mj["backup_id"].is_string() || mj["backup_id"] != bid || !mj["snapshot_sha256"].is_string() || mj["snapshot_sha256"] != planning::ComputeSha256Hex(snap_raw.data(), snap_raw.size()) || sj.is_discarded() || !sj.is_object() || !sj["schema_version"].is_string() || sj["schema_version"] != "controller-backup-snapshot/1.1" || !sj.contains("programs") || !sj.contains("nabot")) return fail(IpcErrorCode::PREFLIGHT_FAILED, "backup_sha256_or_schema_invalid");
    const auto prev_r = recipes_; const auto prev_w = weaves_; const uint64_t prev_rr = recipe_cat_rev_, prev_wr = weave_cat_rev_;
    if (!ImportNabotSnapshot(sj["nabot"])) return fail(IpcErrorCode::PREFLIGHT_FAILED, "backup_nabot_snapshot_corrupt");
    if (!PersistWeaves() || !PersistRecipes() || (ctx_.BurstProgMod() && !ctx_.BurstProgMod()->ImportBackupSnapshot(sj["programs"]))) {
        recipes_ = prev_r; weaves_ = prev_w; recipe_cat_rev_ = prev_rr; weave_cat_rev_ = prev_wr;
        (void)PersistWeaves(); (void)PersistRecipes();
        return fail(IpcErrorCode::PREFLIGHT_FAILED, "backup_restore_atomic_rollback");
    }
    ctx_.SafeStopOnShutdown(); orch.NotifyContextSilentClear(exec::SilentClearReason::PROGRAM_EDIT); return ok_env("CONTROLLER_BACKUP_RESTORED", {{"backup_id", bid}, {"snapshot_sha256", mj["snapshot_sha256"]}, {"restored", true}});
    } catch (...) { return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_payload_type"); }
}
}  // namespace robotcontroller::ipc
