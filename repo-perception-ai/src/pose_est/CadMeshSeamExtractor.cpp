#include "robotperception/pose_est/CadMeshSeamExtractor.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
namespace robotperception::pose_est {
namespace {
using Vec3 = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846, kRadToDeg = 180.0 / kPi;
bool Fin3(const Vec3& v, double cap = 1.0e5) noexcept { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]) && std::abs(v[0]) <= cap && std::abs(v[1]) <= cap && std::abs(v[2]) <= cap; }
Vec3 Sub(const Vec3& a, const Vec3& b) noexcept { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 Add(const Vec3& a, const Vec3& b) noexcept { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vec3 Scale(const Vec3& a, double s) noexcept { return {a[0] * s, a[1] * s, a[2] * s}; }
double Dot(const Vec3& a, const Vec3& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3 Cross(const Vec3& a, const Vec3& b) noexcept { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double Norm(const Vec3& a) noexcept { return std::hypot(a[0], std::hypot(a[1], a[2])); }
bool OptJStr(const nlohmann::json& j, const char* k, const char* def, std::string& out) noexcept { const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_string() && (out = it->get<std::string>(), true)); }
bool OptJNum(const nlohmann::json& j, const char* k, double def, double& out) noexcept { const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_number() && std::isfinite(out = it->get<double>())); }
bool IsDosStem(std::string s) noexcept { if (const auto d = s.find('.'); d != std::string::npos) s.resize(d); for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c))); return s == "CON" || s == "PRN" || s == "AUX" || s == "NUL" || ((s.rfind("COM", 0) == 0 || s.rfind("LPT", 0) == 0) && s.size() == 4u && std::isdigit(static_cast<unsigned char>(s[3])) && s[3] != '0'); }
bool MakeValidTri(const Vec3& a, const Vec3& b, const Vec3& c, CadTriangle3D& out) noexcept {
    const Vec3 cr = Cross(Sub(b, a), Sub(c, a)); const double len = Norm(cr);
    return Fin3(a) && Fin3(b) && Fin3(c) && std::isfinite(len) && len > 1.0e-7 && (out = {{a, b, c}, {cr[0] / len, cr[1] / len, cr[2] / len}}, true);
}
CadMeshBody MakeBoxBody(const std::string& id, const Vec3& mn, const Vec3& mx) {
    const double x0 = mn[0], y0 = mn[1], z0 = mn[2], x1 = mx[0], y1 = mx[1], z1 = mx[2];
    const Vec3 q[6][4] = {{{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}}, {{x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0}},
                          {{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}}, {{x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}},
                          {{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}}, {{x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}}};
    CadMeshBody b{id, {}}; b.triangles.reserve(12);
    for (const auto& f : q) { CadTriangle3D t0{}, t1{}; if (MakeValidTri(f[0], f[1], f[2], t0)) b.triangles.push_back(t0); if (MakeValidTri(f[0], f[2], f[3], t1)) b.triangles.push_back(t1); }
    return b;
}
double DistPtSegSq(const Vec3& p, const Vec3& a, const Vec3& b) noexcept {
    const Vec3 ab = Sub(b, a), d = Sub(p, Add(a, Scale(ab, (Dot(ab, ab) > 1e-12) ? std::clamp(Dot(Sub(p, a), ab) / Dot(ab, ab), 0.0, 1.0) : 0.0))); return Dot(d, d);
}
double DistPtTri(const Vec3& p, const CadTriangle3D& tr) noexcept {
    const Vec3 ab = Sub(tr.v[1], tr.v[0]), ac = Sub(tr.v[2], tr.v[0]), ap = Sub(p, tr.v[0]);
    const double d00 = Dot(ab, ab), d01 = Dot(ab, ac), d11 = Dot(ac, ac), d20 = Dot(ap, ab), d21 = Dot(ap, ac), den = d00 * d11 - d01 * d01;
    if (den > 1.0e-12) { const double v = (d11 * d20 - d01 * d21) / den, w = (d00 * d21 - d01 * d20) / den; if (v >= -1e-9 && w >= -1e-9 && v + w <= 1.0 + 1e-9) return std::abs(Dot(ap, tr.normal)); }
    return std::sqrt(std::min({DistPtSegSq(p, tr.v[0], tr.v[1]), DistPtSegSq(p, tr.v[1], tr.v[2]), DistPtSegSq(p, tr.v[2], tr.v[0])}));
}
bool RayHitsTri(const Vec3& orig, const Vec3& dir, double max_t, const CadTriangle3D& tr) noexcept {
    const Vec3 e1 = Sub(tr.v[1], tr.v[0]), e2 = Sub(tr.v[2], tr.v[0]), pv = Cross(dir, e2);
    const double det = Dot(e1, pv); if (std::abs(det) < 1.0e-9) return false;
    const double inv = 1.0 / det; const Vec3 tv = Sub(orig, tr.v[0]); const double u = Dot(tv, pv) * inv;
    if (u < -1.0e-6 || u > 1.0 + 1.0e-6) return false;
    const Vec3 qv = Cross(tv, e1); const double v = Dot(dir, qv) * inv, t = Dot(e2, qv) * inv;
    return v >= -1.0e-6 && u + v <= 1.0 + 1.0e-6 && t > 1.0e-3 && t <= max_t;
}
struct Patch { std::size_t body_idx = 0; Vec3 n{0, 0, 1}, mn{1e9, 1e9, 1e9}, mx{-1e9, -1e9, -1e9}; double d = 0.0; bool internal_mating = false; std::vector<CadTriangle3D> tris; std::vector<std::pair<Vec3, Vec3>> boundary; };
double DistPtPatch(const Vec3& p, const Patch& pt) noexcept { double b = 1e9; for (const auto& t : pt.tris) b = std::min(b, DistPtTri(p, t)); return b; }
double DistPtBoundary(const Vec3& p, const Patch& pt) noexcept { double b = 1e9; for (const auto& e : pt.boundary) b = std::min(b, std::sqrt(DistPtSegSq(p, e.first, e.second))); return b; }
}  // namespace
const char* ToString(CadSeamJointKind k) noexcept { static const char* const s[] = {"BUTT", "FILLET", "LAP", "V_GROOVE", "CORNER"}; return static_cast<unsigned>(k) < 5u ? s[static_cast<unsigned>(k)] : "UNKNOWN"; }
bool IsSafeRelativeStlPath(const std::filesystem::path& allowed_dir, const std::string& rel_utf8, std::filesystem::path& out_path) noexcept {
    try {
        if (allowed_dir.empty() || rel_utf8.empty() || rel_utf8.size() > 128u || !contracts::IsValidUtf8NoNul(rel_utf8) || rel_utf8[0] == '/') return false;
        for (unsigned char c : rel_utf8) if (c < 0x21u || c > 0x7Eu || c == ':' || c == '\\' || c == '"' || c == '<' || c == '>' || c == '|' || c == '?' || c == '*') return false;
        const auto rel_p = std::filesystem::path(rel_utf8);
        if (rel_p.is_absolute() || rel_p.has_root_name() || rel_p.has_root_directory()) return false;
        std::filesystem::path cur = allowed_dir.lexically_normal(); std::error_code ec;
        for (const auto& part : rel_p) {
            const std::string ps = part.string(); if (ps.empty() || ps == "." || ps == ".." || IsDosStem(ps)) return false;
            cur /= part; if (std::filesystem::exists(cur, ec) && std::filesystem::is_symlink(cur, ec)) return false;
        }
        std::string ext = rel_p.extension().string(); for (char& ch : ext) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        const auto base_n = allowed_dir.lexically_normal(), cand_n = (base_n / rel_p).lexically_normal(), rel_chk = cand_n.lexically_relative(base_n);
        if (ext != ".stl" || rel_p.stem().empty() || rel_chk.empty() || rel_chk.string().rfind("..", 0) == 0) return false;
        out_path = cand_n; return true;
    } catch (...) { return false; }
}
contracts::PerceptionStatus LoadStlMeshBounded(const std::filesystem::path& stl_path, const std::string& body_id, CadMeshBody& out_body) {
    if (!contracts::IsSafePerceptionId(body_id)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
    std::error_code ec; if (!std::filesystem::is_regular_file(stl_path, ec) || ec || std::filesystem::is_symlink(stl_path, ec)) return contracts::PerceptionStatus::IO_ERROR;
    const auto fsz = std::filesystem::file_size(stl_path, ec); if (ec || fsz < 16u || fsz > 8u * 1024u * 1024u) return contracts::PerceptionStatus::PARSE_ERROR;
    std::ifstream in(stl_path, std::ios::binary); if (!in.is_open()) return contracts::PerceptionStatus::IO_ERROR;
    std::string buf(static_cast<std::size_t>(fsz), '\0'); in.read(buf.data(), static_cast<std::streamsize>(fsz)); if (!in) return contracts::PerceptionStatus::IO_ERROR;
    CadMeshBody parsed{body_id, {}}; uint32_t bin_cnt = 0; if (fsz >= 84u) std::memcpy(&bin_cnt, buf.data() + 80, 4);
    const bool looks_ascii = contracts::IsValidUtf8NoNul(buf) && buf.compare(0, 5, "solid") == 0 && buf.find("facet") != std::string::npos && buf.find("endsolid") != std::string::npos;
    if (fsz >= 84u && bin_cnt >= 1u && bin_cnt <= 65536u && 84ULL + 50ULL * bin_cnt == fsz && !looks_ascii) {
        parsed.triangles.reserve(bin_cnt);
        for (uint32_t i = 0; i < bin_cnt; ++i) {
            float raw[9]{}; std::memcpy(raw, buf.data() + 84u + 50u * i + 12u, 36u); CadTriangle3D tr{};
            if (!MakeValidTri({raw[0], raw[1], raw[2]}, {raw[3], raw[4], raw[5]}, {raw[6], raw[7], raw[8]}, tr)) return contracts::PerceptionStatus::PARSE_ERROR;
            parsed.triangles.push_back(tr);
        }
    } else if (looks_ascii) {
        std::istringstream iss(buf); std::string tok; std::vector<Vec3> vbuf;
        while (iss >> tok) {
            if (tok != "vertex") continue;
            Vec3 v{}; if (!(iss >> v[0] >> v[1] >> v[2])) return contracts::PerceptionStatus::PARSE_ERROR;
            vbuf.push_back(v);
            if (vbuf.size() == 3u) {
                CadTriangle3D tr{}; if (parsed.triangles.size() >= 65536u || !MakeValidTri(vbuf[0], vbuf[1], vbuf[2], tr)) return contracts::PerceptionStatus::PARSE_ERROR;
                parsed.triangles.push_back(tr); vbuf.clear();
            }
        }
        if (!vbuf.empty() || parsed.triangles.empty()) return contracts::PerceptionStatus::PARSE_ERROR;
    } else return contracts::PerceptionStatus::PARSE_ERROR;
    out_body = std::move(parsed); return contracts::PerceptionStatus::OK;
}
contracts::PerceptionStatus ParseCadAssemblyJson(const std::string& json_utf8, const std::filesystem::path& allowed_stl_dir, CadMeshAssembly& out_asm) {
    try {
        if (json_utf8.empty() || json_utf8.size() > 524288u || !contracts::IsValidUtf8NoNul(json_utf8)) return contracts::PerceptionStatus::PARSE_ERROR;
        const auto j = nlohmann::json::parse(json_utf8, nullptr, false); if (j.is_discarded() || !j.is_object()) return contracts::PerceptionStatus::PARSE_ERROR;
        if (!j.contains("schema_version") || !j["schema_version"].is_string() || j["schema_version"].get<std::string>() != kCadAssemblySchema) return contracts::PerceptionStatus::UNSUPPORTED_VERSION;
        std::string ulen, aid;
        if (!j.contains("units") || !j["units"].is_object() || !OptJStr(j["units"], "length", "", ulen) || ulen != "mm") return contracts::PerceptionStatus::MISSING_OR_INVALID_UNITS;
        if (!OptJStr(j, "assembly_id", "cad_asm_01", aid) || !contracts::IsSafePerceptionId(aid) || !j.contains("bodies") || !j["bodies"].is_array() || j["bodies"].empty() || j["bodies"].size() > 32u) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        CadMeshAssembly res{aid, {}}; std::size_t total_tris = 0;
        for (const auto& jb : j["bodies"]) {
            if (!jb.is_object() || !jb.contains("body_id") || !jb["body_id"].is_string()) return contracts::PerceptionStatus::INVALID_ARGUMENT;
            const std::string bid = jb["body_id"].get<std::string>(); if (!contracts::IsSafePerceptionId(bid)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
            CadMeshBody body{bid, {}};
            if (jb.contains("stl_file")) {
                std::filesystem::path sp{};
                if (!jb["stl_file"].is_string() || !IsSafeRelativeStlPath(allowed_stl_dir, jb["stl_file"].get<std::string>(), sp)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
                if (const auto st = LoadStlMeshBounded(sp, bid, body); st != contracts::PerceptionStatus::OK) return st;
            } else if (jb.contains("box_mm") && jb["box_mm"].is_object() && jb["box_mm"].contains("min") && jb["box_mm"].contains("max") &&
                       jb["box_mm"]["min"].is_array() && jb["box_mm"]["min"].size() == 3u && jb["box_mm"]["max"].is_array() && jb["box_mm"]["max"].size() == 3u) {
                Vec3 mn{}, mx{};
                for (std::size_t k = 0; k < 3; ++k) {
                    if (!jb["box_mm"]["min"][k].is_number() || !jb["box_mm"]["max"][k].is_number()) return contracts::PerceptionStatus::PARSE_ERROR;
                    mn[k] = jb["box_mm"]["min"][k].get<double>(); mx[k] = jb["box_mm"]["max"][k].get<double>();
                }
                if (!Fin3(mn) || !Fin3(mx) || mn[0] >= mx[0] || mn[1] >= mx[1] || mn[2] >= mx[2]) return contracts::PerceptionStatus::INVALID_OBB;
                body = MakeBoxBody(bid, mn, mx); if (body.triangles.size() != 12u) return contracts::PerceptionStatus::INVALID_OBB;
            } else if (jb.contains("triangles") && jb["triangles"].is_array() && !jb["triangles"].empty() && jb["triangles"].size() <= 65536u) {
                for (const auto& jt : jb["triangles"]) {
                    if (!jt.is_array() || jt.size() != 3u) return contracts::PerceptionStatus::PARSE_ERROR;
                    Vec3 tv[3]{};
                    for (int v = 0; v < 3; ++v) {
                        if (!jt[v].is_array() || jt[v].size() != 3u) return contracts::PerceptionStatus::PARSE_ERROR;
                        for (int c = 0; c < 3; ++c) { if (!jt[v][c].is_number()) return contracts::PerceptionStatus::PARSE_ERROR; tv[v][static_cast<std::size_t>(c)] = jt[v][c].get<double>(); }
                    }
                    CadTriangle3D tr{}; if (!MakeValidTri(tv[0], tv[1], tv[2], tr)) return contracts::PerceptionStatus::PARSE_ERROR;
                    body.triangles.push_back(tr);
                }
            } else return contracts::PerceptionStatus::INVALID_ARGUMENT;
            total_tris += body.triangles.size(); if (body.triangles.empty() || total_tris > 65536u) return contracts::PerceptionStatus::PARSE_ERROR;
            res.bodies.push_back(std::move(body));
        }
        out_asm = std::move(res); return contracts::PerceptionStatus::OK;
    } catch (...) { return contracts::PerceptionStatus::PARSE_ERROR; }
}
CadMeshAssembly BuildDefaultGussetBoxCadAssembly(double s) {
    return (!std::isfinite(s) || s <= 0.1 || s > 20.0) ? CadMeshAssembly{} : CadMeshAssembly{"gusset_box_v1", {
        MakeBoxBody("base_plate", {-70 * s, -60 * s, -10 * s}, {70 * s, 60 * s, 0}), MakeBoxBody("vertical_web", {-40 * s, 0, 0}, {40 * s, 8 * s, 55 * s}),
        MakeBoxBody("butt_extension", {70 * s, -45 * s, -10 * s}, {120 * s, 45 * s, 0}), MakeBoxBody("overhang_cap", {-45 * s, 8 * s, 16 * s}, {45 * s, 55 * s, 24 * s})}};
}
contracts::PerceptionStatus ExtractCadMeshSeams(const CadMeshAssembly& assembly, const std::array<double, 16>& T_base_workpiece,
    const CadSeamExtractorConfig& cfg, CadSeamProposalBatch& io_batch) {
    const auto t0 = std::chrono::steady_clock::now();
    std::array<double, 16> inv_bw{}; double tf_err = 0.0;
    if (!scene_graph::VerifyRigidTransformSE3(T_base_workpiece, inv_bw, tf_err)) return contracts::PerceptionStatus::INVALID_TRANSFORM;
    if (assembly.bodies.empty() || assembly.bodies.size() > 32u || !std::isfinite(cfg.proximity_gap_mm) || cfg.proximity_gap_mm <= 0.0 ||
        !std::isfinite(cfg.min_seam_length_mm) || cfg.min_seam_length_mm < 2.0 || !std::isfinite(cfg.torch_ray_length_mm) ||
        cfg.torch_ray_length_mm < 10.0 || !std::isfinite(cfg.min_openness_deg) || cfg.min_openness_deg <= 0.0 || cfg.cone_rays < 4u || cfg.cone_rays > 128u)
        return contracts::PerceptionStatus::INVALID_ARGUMENT;
    std::vector<Patch> patches; std::vector<CadTriangle3D> all_tris;
    for (std::size_t bi = 0; bi < assembly.bodies.size(); ++bi) {
        if (assembly.bodies[bi].triangles.empty() || all_tris.size() + assembly.bodies[bi].triangles.size() > 65536u) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        for (const auto& raw_t : assembly.bodies[bi].triangles) {
            CadTriangle3D tr{}; if (!MakeValidTri(raw_t.v[0], raw_t.v[1], raw_t.v[2], tr)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
            all_tris.push_back(tr); bool merged = false;
            for (auto& pt : patches) if (pt.body_idx == bi && Dot(pt.n, tr.normal) > 0.999 && std::abs(Dot(pt.n, tr.v[0]) - pt.d) < 0.05) { pt.tris.push_back(tr); merged = true; break; }
            if (!merged) patches.push_back({bi, tr.normal, {1e9, 1e9, 1e9}, {-1e9, -1e9, -1e9}, Dot(tr.normal, tr.v[0]), false, {tr}, {}});
        }
    }
    for (auto& pt : patches) {
        std::vector<std::pair<Vec3, Vec3>> raw_edges;
        for (const auto& tr : pt.tris) for (int k = 0; k < 3; ++k) {
            for (int c = 0; c < 3; ++c) { pt.mn[c] = std::min(pt.mn[c], tr.v[k][c]); pt.mx[c] = std::max(pt.mx[c], tr.v[k][c]); }
            raw_edges.push_back({tr.v[k], tr.v[(k + 1) % 3]});
        }
        for (std::size_t i = 0; i < raw_edges.size(); ++i) { bool sh = false; for (std::size_t j = 0; j < raw_edges.size(); ++j)
                if (i != j && ((Norm(Sub(raw_edges[i].first, raw_edges[j].second)) < 1e-3 && Norm(Sub(raw_edges[i].second, raw_edges[j].first)) < 1e-3) ||
                               (Norm(Sub(raw_edges[i].first, raw_edges[j].first)) < 1e-3 && Norm(Sub(raw_edges[i].second, raw_edges[j].second)) < 1e-3))) { sh = true; break; }
            if (!sh) pt.boundary.push_back(raw_edges[i]);
        }
        for (bool chg = true; chg;) {
            chg = false;
            for (std::size_t a = 0; a < pt.boundary.size() && !chg; ++a) {
                const Vec3 va = Sub(pt.boundary[a].second, pt.boundary[a].first); const double la = Norm(va); if (la <= 1e-6) continue;
                const Vec3 dir = Scale(va, 1.0 / la);
                for (std::size_t b = a + 1; b < pt.boundary.size(); ++b) {
                    const Vec3 vb = Sub(pt.boundary[b].second, pt.boundary[b].first); const double lb = Norm(vb); if (lb <= 1e-6) continue;
                    if (std::abs(Dot(dir, Scale(vb, 1.0 / lb))) <= 0.999 || Norm(Cross(Sub(pt.boundary[b].first, pt.boundary[a].first), dir)) > 1e-2) continue;
                    const double s0 = Dot(Sub(pt.boundary[b].first, pt.boundary[a].first), dir), s1 = Dot(Sub(pt.boundary[b].second, pt.boundary[a].first), dir);
                    if (std::max(0.0, std::min(s0, s1)) > std::min(la, std::max(s0, s1)) + 1e-2) continue;
                    const double lo = std::min({0.0, la, s0, s1}), hi = std::max({0.0, la, s0, s1});
                    pt.boundary[a] = {Add(pt.boundary[a].first, Scale(dir, lo)), Add(pt.boundary[a].first, Scale(dir, hi))};
                    pt.boundary.erase(pt.boundary.begin() + static_cast<std::ptrdiff_t>(b)); chg = true; break;
                }
            }
        }
    }
    for (std::size_t i = 0; i < patches.size(); ++i) for (std::size_t j = 0; j < patches.size(); ++j) {
            if (patches[i].body_idx == patches[j].body_idx || Dot(patches[i].n, patches[j].n) > -0.96) continue;
            bool all_cov = true;
            for (const auto& tr : patches[i].tris) for (const auto& v : tr.v) if (DistPtPatch(v, patches[j]) > 0.5) { all_cov = false; break; }
            if (all_cov) { patches[i].internal_mating = true; break; }
        }
    auto has_exposed_side = [&](const Patch& pt, const Vec3& mid, const Vec3& tang) {
        const Vec3 mp = Sub(mid, Scale(pt.n, Dot(mid, pt.n) - pt.d)), lat = Cross(pt.n, tang);
        for (double sgn : {-1.0, 1.0}) {
            const Vec3 p_s = Add(mp, Scale(lat, sgn)); if (DistPtPatch(p_s, pt) > 0.25) continue;
            bool bur = false; for (const auto& pk : patches) if (pk.body_idx != pt.body_idx && Dot(pk.n, pt.n) < -0.95 && DistPtPatch(p_s, pk) < 0.5) { bur = true; break; }
            if (!bur) return true;
        }
        return false;
    };
    std::vector<CadSeamCandidate> cands;
    auto try_edge = [&](const Patch& src, const Patch& dst, std::size_t ba, std::size_t bb, bool sb) {
        const double c_dot = std::clamp(Dot(src.n, dst.n), -1.0, 1.0); if (c_dot < -0.92 || (sb && c_dot > 0.866)) return;
        for (const auto& ed : src.boundary) {
            const double elen = Norm(Sub(ed.second, ed.first)); if (elen < cfg.min_seam_length_mm) continue;
            const int N = std::clamp(static_cast<int>(std::ceil(elen / 2.0)), 8, 96); int i0 = -1, i1 = -1;
            for (int s = 0; s <= N; ++s) if (DistPtPatch(Add(ed.first, Scale(Sub(ed.second, ed.first), static_cast<double>(s) / N)), dst) <= cfg.proximity_gap_mm) { if (i0 < 0) i0 = s; i1 = s; }
            if (i0 < 0 || i1 <= i0) continue;
            const Vec3 p0 = Add(ed.first, Scale(Sub(ed.second, ed.first), static_cast<double>(i0) / N)), p1 = Add(ed.first, Scale(Sub(ed.second, ed.first), static_cast<double>(i1) / N));
            const double slen = Norm(Sub(p1, p0)); if (slen < cfg.min_seam_length_mm) continue;
            const Vec3 mid = Scale(Add(p0, p1), 0.5), tang = Scale(Sub(p1, p0), 1.0 / slen);
            if (!sb && (!has_exposed_side(src, mid, tang) || !has_exposed_side(dst, mid, tang))) continue;
            CadSeamJointKind kind = CadSeamJointKind::FILLET; Vec3 n_torch = src.n; double dih = 180.0 - std::acos(c_dot) * kRadToDeg;
            if (c_dot > 0.94) {
                const double step_h = std::abs(Dot(Sub(dst.tris[0].v[0], src.tris[0].v[0]), src.n));
                if (step_h <= 0.6) { if (DistPtBoundary(mid, dst) > cfg.proximity_gap_mm) continue; kind = CadSeamJointKind::BUTT; dih = 180.0; }
                else { kind = CadSeamJointKind::LAP; dih = 90.0; }
            } else {
                double max_a = -1e9, max_b = -1e9;
                for (const auto& t : src.tris) for (const auto& v : t.v) max_a = std::max(max_a, Dot(Sub(v, mid), dst.n));
                for (const auto& t : dst.tris) for (const auto& v : t.v) max_b = std::max(max_b, Dot(Sub(v, mid), src.n));
                if (sb && !(max_a > 1.0 && max_b > 1.0)) continue;
                const Vec3 bis = Add(src.n, dst.n); const double bn = Norm(bis); if (bn < 1e-6) continue;
                n_torch = Scale(bis, 1.0 / bn);
                kind = (max_a > 1.0 && max_b > 1.0) ? ((!sb && DistPtBoundary(mid, dst) <= cfg.proximity_gap_mm) ? CadSeamJointKind::V_GROOVE : CadSeamJointKind::FILLET) : CadSeamJointKind::CORNER;
            }
            bool dup = false;
            for (const auto& ex : cands) if (ex.body_a == assembly.bodies[ba].body_id && ex.body_b == assembly.bodies[bb].body_id &&
                    Norm(Sub(Scale(Add(ex.points_wp_mm.front(), ex.points_wp_mm.back()), 0.5), mid)) < 3.0 &&
                    std::abs(Dot(ex.seam_tangent_wp, tang)) > 0.95 && Dot(ex.surface_normal_wp, n_torch) > 0.85) { dup = true; break; }
            if (!dup) cands.push_back({"", assembly.bodies[ba].body_id, assembly.bodies[bb].body_id, "proposal", kind, dih, slen, 90.0, 0.9, true, {p0, mid, p1}, {}, n_torch, tang});
        }
    };
    for (std::size_t i = 0; i < patches.size(); ++i) {
        if (patches[i].internal_mating) continue;
        for (std::size_t j = i + 1; j < patches.size(); ++j) {
            if (patches[j].internal_mating) continue;
            if (patches[i].mx[0] + cfg.proximity_gap_mm < patches[j].mn[0] || patches[j].mx[0] + cfg.proximity_gap_mm < patches[i].mn[0] ||
                patches[i].mx[1] + cfg.proximity_gap_mm < patches[j].mn[1] || patches[j].mx[1] + cfg.proximity_gap_mm < patches[i].mn[1] ||
                patches[i].mx[2] + cfg.proximity_gap_mm < patches[j].mn[2] || patches[j].mx[2] + cfg.proximity_gap_mm < patches[i].mn[2]) continue;
            const auto ba = std::min(patches[i].body_idx, patches[j].body_idx), bb = std::max(patches[i].body_idx, patches[j].body_idx);
            const bool sb = (ba == bb);
            try_edge(patches[i], patches[j], ba, bb, sb); try_edge(patches[j], patches[i], ba, bb, sb);
        }
    }
    if (cands.empty()) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
    std::sort(cands.begin(), cands.end(), [](const CadSeamCandidate& a, const CadSeamCandidate& b) { return (a.joint_kind != b.joint_kind) ? (int(a.joint_kind) < int(b.joint_kind)) : (a.points_wp_mm[1][2] > b.points_wp_mm[1][2]); });
    uint32_t acc_cnt = 0, occ_cnt = 0;
    for (std::size_t idx = 0; idx < cands.size(); ++idx) {
        auto& c = cands[idx];
        c.seam_id = (idx + 1u < 10u ? "cad_seam_0" : "cad_seam_") + std::to_string(idx + 1u); c.review_status = "proposal";
        c.localized_base_mm.clear(); for (const auto& pw : c.points_wp_mm) c.localized_base_mm.push_back(scene_graph::TransformPointSE3(T_base_workpiece, pw));
        Vec3 u = Cross(c.surface_normal_wp, (std::abs(c.surface_normal_wp[0]) < 0.9) ? Vec3{1, 0, 0} : Vec3{0, 1, 0});
        u = Scale(u, 1.0 / Norm(u)); const Vec3 v = Cross(c.surface_normal_wp, u);
        int clear_rays = 0, total_rays = 0; bool center_blocked = false;
        for (double alpha : {0.2, 0.5, 0.8}) {
            const Vec3 orig = Add(Add(c.points_wp_mm.front(), Scale(Sub(c.points_wp_mm.back(), c.points_wp_mm.front()), alpha)), Scale(c.surface_normal_wp, 0.25));
            bool c_hit = false;
            for (const auto& tr : all_tris) if (RayHitsTri(orig, c.surface_normal_wp, cfg.torch_ray_length_mm, tr)) { c_hit = true; break; }
            ++total_rays; if (c_hit) center_blocked = true; else ++clear_rays;
            for (uint32_t ri = 0; ri < cfg.cone_rays; ++ri) {
                const double phi = (2.0 * kPi * ri) / cfg.cone_rays, tilt = ((ri % 2u) == 0u ? 15.0 : 28.0) * (kPi / 180.0);
                const Vec3 dir = Add(Scale(c.surface_normal_wp, std::cos(tilt)), Scale(Add(Scale(u, std::cos(phi)), Scale(v, std::sin(phi))), std::sin(tilt)));
                bool hit = false;
                for (const auto& tr : all_tris) if (RayHitsTri(orig, dir, cfg.torch_ray_length_mm, tr)) { hit = true; break; }
                ++total_rays; if (!hit) ++clear_rays;
            }
        }
        const double frac = static_cast<double>(clear_rays) / static_cast<double>(std::max(1, total_rays));
        c.spatial_openness_deg = center_blocked ? std::min(15.0 * frac, 0.45 * cfg.min_openness_deg) : (90.0 * frac);
        c.is_accessible = !center_blocked && (c.spatial_openness_deg >= cfg.min_openness_deg);
        c.confidence = std::clamp(0.55 + 0.43 * frac, 0.1, 0.99);
        if (c.is_accessible) ++acc_cnt; else ++occ_cnt;
    }
    io_batch.assembly_id = assembly.assembly_id; io_batch.review_status = "proposal"; io_batch.T_base_workpiece = T_base_workpiece;
    io_batch.total_candidates = static_cast<uint32_t>(cands.size()); io_batch.accessible_count = acc_cnt; io_batch.occluded_count = occ_cnt;
    io_batch.inference_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    io_batch.seams = std::move(cands); return contracts::PerceptionStatus::OK;
}
bool HandleExtractCadSeamsPayload(const std::string& req_payload_json, const std::filesystem::path& allowed_stl_dir, const std::array<double, 16>& T_base_workpiece,
    uint64_t ts_ns, uint64_t scene_rev, uint64_t seq, const std::string& wp_frame, const std::string& model_ver, const std::string& model_sha,
    const std::string& lane, CadSeamProposalBatch& out_batch, std::string& out_json, std::string& out_err_code, std::string& out_err_detail) {
    try {
        const auto pl = nlohmann::json::parse(req_payload_json, nullptr, false);
        if (pl.is_discarded() || !pl.is_object()) { out_err_code = "INVALID_PAYLOAD"; out_err_detail = "bad_payload"; return false; }
        bool only_acc = false;
        if (pl.contains("only_accessible") && (!pl["only_accessible"].is_boolean() || ((only_acc = pl["only_accessible"].get<bool>()), false))) { out_err_code = "INVALID_PAYLOAD"; out_err_detail = "invalid_only_accessible"; return false; }
        CadSeamExtractorConfig cfg{};
        if (!OptJNum(pl, "min_seam_length_mm", cfg.min_seam_length_mm, cfg.min_seam_length_mm) || !OptJNum(pl, "min_openness_deg", cfg.min_openness_deg, cfg.min_openness_deg)) { out_err_code = "INVALID_PAYLOAD"; out_err_detail = "invalid_extractor_thresholds"; return false; }
        CadMeshAssembly asm_m{};
        if (pl.contains("cad_assembly")) {
            if (!pl["cad_assembly"].is_string() && !pl["cad_assembly"].is_object()) { out_err_code = "INVALID_PAYLOAD"; out_err_detail = "bad_cad_assembly"; return false; }
            const std::string raw = pl["cad_assembly"].is_string() ? pl["cad_assembly"].get<std::string>() : pl["cad_assembly"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
            if (const auto pst = ParseCadAssemblyJson(raw, allowed_stl_dir, asm_m); pst != contracts::PerceptionStatus::OK) { out_err_code = contracts::ToString(pst); out_err_detail = "cad_assembly_parse_failed"; return false; }
        } else {
            std::string preset; double scale = 1.0;
            if (!OptJStr(pl, "cad_preset", "gusset_box", preset) || !OptJNum(pl, "cad_scale", 1.0, scale) || preset != "gusset_box" || (asm_m = BuildDefaultGussetBoxCadAssembly(scale)).bodies.empty()) { out_err_code = "INVALID_PAYLOAD"; out_err_detail = "invalid_cad_preset_or_scale"; return false; }
        }
        out_batch = {}; out_batch.proposal_id = "cadp_" + std::to_string(seq); out_batch.workpiece_frame_id = wp_frame;
        out_batch.ts_ns = ts_ns; out_batch.scene_revision = scene_rev; out_batch.model_version = model_ver; out_batch.model_sha256 = model_sha; out_batch.rollout_lane = lane;
        if (const auto est = ExtractCadMeshSeams(asm_m, T_base_workpiece, cfg, out_batch); est != contracts::PerceptionStatus::OK) { out_err_code = contracts::ToString(est); out_err_detail = "cad_seam_extract_failed"; return false; }
        if (only_acc) { out_batch.seams.erase(std::remove_if(out_batch.seams.begin(), out_batch.seams.end(), [](const CadSeamCandidate& s) { return !s.is_accessible; }), out_batch.seams.end()); if (out_batch.seams.empty()) { out_err_code = "INSUFFICIENT_INLIERS"; out_err_detail = "no_accessible_cad_seams"; return false; } }
        nlohmann::json sarr = nlohmann::json::array();
        for (const auto& s : out_batch.seams) sarr.push_back({{"seam_id", s.seam_id}, {"body_a", s.body_a}, {"body_b", s.body_b}, {"review_status", "proposal"}, {"joint_kind", ToString(s.joint_kind)},
                            {"dihedral_deg", s.dihedral_deg}, {"length_mm", s.length_mm}, {"spatial_openness_deg", s.spatial_openness_deg}, {"is_accessible", s.is_accessible},
                            {"confidence", s.confidence}, {"points_wp_mm", s.points_wp_mm}, {"localized_base_mm", s.localized_base_mm},
                            {"surface_normal_wp", s.surface_normal_wp}, {"seam_tangent_wp", s.seam_tangent_wp}});
        out_json = nlohmann::json{{"proposal_id", out_batch.proposal_id}, {"assembly_id", out_batch.assembly_id}, {"workpiece_frame_id", out_batch.workpiece_frame_id},
            {"review_status", "proposal"}, {"model_id", out_batch.model_id}, {"model_version", out_batch.model_version}, {"model_sha256", out_batch.model_sha256},
            {"rollout_lane", out_batch.rollout_lane}, {"ts_ns", out_batch.ts_ns}, {"scene_revision", out_batch.scene_revision}, {"T_base_workpiece", out_batch.T_base_workpiece},
            {"inference_ms", out_batch.inference_ms}, {"total_candidates", out_batch.total_candidates}, {"accessible_count", out_batch.accessible_count},
            {"occluded_count", out_batch.occluded_count}, {"seams", std::move(sarr)}}.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        return true;
    } catch (...) { out_err_code = "INVALID_PAYLOAD"; out_err_detail = "cad_payload_exception"; return false; }
}
}  // namespace robotperception::pose_est
