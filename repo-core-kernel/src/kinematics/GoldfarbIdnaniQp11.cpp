#include "kinematics/GoldfarbIdnaniQp11.hpp"
#include <cmath>
#include <limits>
namespace robotcore::kinematics::detail {
namespace {
constexpr std::size_t kN = kGiMaxVars, kM = kGiMaxIneq;
constexpr double kPinTol = 1.0e-13, kInf = std::numeric_limits<double>::infinity();
bool Fin(double v) noexcept { return std::isfinite(v); }
double MaxD(double a, double b) noexcept { return (a > b) ? a : b; }
double MinD(double a, double b) noexcept { return (a < b) ? a : b; }
double ClampD(double v, double lo, double hi) noexcept { return (v < lo) ? lo : ((v > hi) ? hi : v); }
std::size_t Sz(int i) noexcept { return static_cast<std::size_t>(i); }

bool CholeskyAndInvUpper(int nf, const std::array<double, kN * kN>& H, std::array<double, kN * kN>& L, std::array<double, kN * kN>& J) noexcept {
    L.fill(0.0); J.fill(0.0); double h_max = 1.0;
    for (int i = 0; i < nf; ++i) h_max = MaxD(h_max, std::abs(H[kN * Sz(i) + Sz(i)]));
    const double min_piv = 1.0e-18 * h_max;
    for (int i = 0; i < nf; ++i) for (int j = 0; j <= i; ++j) {
        double s = H[kN * Sz(i) + Sz(j)]; for (int k = 0; k < j; ++k) s -= L[kN * Sz(i) + Sz(k)] * L[kN * Sz(j) + Sz(k)];
        if (i == j) { if (!Fin(s) || s <= min_piv) return false; L[kN * Sz(i) + Sz(i)] = std::sqrt(s); }
        else { L[kN * Sz(i) + Sz(j)] = s / L[kN * Sz(j) + Sz(j)]; if (!Fin(L[kN * Sz(i) + Sz(j)])) return false; }
    }
    for (int c = 0; c < nf; ++c) {
        J[kN * Sz(c) + Sz(c)] = 1.0 / L[kN * Sz(c) + Sz(c)]; if (!Fin(J[kN * Sz(c) + Sz(c)])) return false;
        for (int r = c - 1; r >= 0; --r) {
            double s = 0.0; for (int k = r + 1; k <= c; ++k) s += L[kN * Sz(k) + Sz(r)] * J[kN * Sz(k) + Sz(c)];
            J[kN * Sz(r) + Sz(c)] = -s / L[kN * Sz(r) + Sz(r)]; if (!Fin(J[kN * Sz(r) + Sz(c)])) return false;
        }
    }
    return true;
}
bool SolveLlt(int nf, const std::array<double, kN * kN>& L, const std::array<double, kN>& rhs, std::array<double, kN>& sol) noexcept {
    std::array<double, kN> w{};
    for (int i = 0; i < nf; ++i) { double s = rhs[Sz(i)]; for (int k = 0; k < i; ++k) s -= L[kN * Sz(i) + Sz(k)] * w[Sz(k)]; w[Sz(i)] = s / L[kN * Sz(i) + Sz(i)]; if (!Fin(w[Sz(i)])) return false; }
    for (int i = nf - 1; i >= 0; --i) { double s = w[Sz(i)]; for (int k = i + 1; k < nf; ++k) s -= L[kN * Sz(k) + Sz(i)] * sol[Sz(k)]; sol[Sz(i)] = s / L[kN * Sz(i) + Sz(i)]; if (!Fin(sol[Sz(i)])) return false; }
    return true;
}
void RotateCols(int nf, std::array<double, kN * kN>& J, int c1, int c2, double c, double s) noexcept {
    for (int i = 0; i < nf; ++i) { const auto r = kN * Sz(i); const double a = J[r + Sz(c1)], b = J[r + Sz(c2)]; J[r + Sz(c1)] = c * a + s * b; J[r + Sz(c2)] = -s * a + c * b; }
}
}  // namespace

GiStatus SolveGoldfarbIdnani11(const GiProblem11& prob, GiSolution11& out) noexcept {
    const int n = prob.n, m = prob.m;
    if (n < 1 || n > static_cast<int>(kN) || m < 0 || m > static_cast<int>(kM) || prob.max_iters == 0u) return GiStatus::NUMERICAL_FAIL;
    std::array<double, kN * kN> Hsym{};
    for (int i = 0; i < n; ++i) {
        if (!Fin(prob.g[Sz(i)]) || !Fin(prob.lo[Sz(i)]) || !Fin(prob.hi[Sz(i)])) return GiStatus::NUMERICAL_FAIL;
        if (prob.lo[Sz(i)] > prob.hi[Sz(i)]) return GiStatus::INFEASIBLE;
        for (int j = 0; j < n; ++j) {
            const double hij = prob.H[kN * Sz(i) + Sz(j)], hji = prob.H[kN * Sz(j) + Sz(i)];
            if (!Fin(hij) || !Fin(hji) || std::abs(hij - hji) > 1.0e-10 * MaxD(1.0, MaxD(std::abs(hij), std::abs(hji)))) return GiStatus::NUMERICAL_FAIL;
            Hsym[kN * Sz(i) + Sz(j)] = 0.5 * (hij + hji);
        }
    }
    for (int r = 0; r < m; ++r) { if (!Fin(prob.d[Sz(r)])) return GiStatus::NUMERICAL_FAIL; for (int c = 0; c < n; ++c) if (!Fin(prob.C[kN * Sz(r) + Sz(c)])) return GiStatus::NUMERICAL_FAIL; }

    std::array<int, kN> fidx{}; std::array<uint8_t, kN> pinned{}; std::array<double, kN> x_full{}; int nf = 0;
    for (int i = 0; i < n; ++i) {
        if (prob.hi[Sz(i)] - prob.lo[Sz(i)] <= kPinTol) { pinned[Sz(i)] = 1u; x_full[Sz(i)] = ClampD(0.5 * (prob.lo[Sz(i)] + prob.hi[Sz(i)]), prob.lo[Sz(i)], prob.hi[Sz(i)]); }
        else fidx[Sz(nf++)] = i;
    }
    std::array<double, kM * kN> Cr{}; std::array<double, kM> dr{}, rsc{}; std::array<int, kM> orow{}; int mr = 0;
    for (int r = 0; r < m; ++r) {
        double rhs = prob.d[Sz(r)], n2 = 0.0;
        for (int i = 0; i < n; ++i) if (pinned[Sz(i)] != 0u) rhs -= prob.C[kN * Sz(r) + Sz(i)] * x_full[Sz(i)];
        for (int a = 0; a < nf; ++a) { const double v = prob.C[kN * Sz(r) + Sz(fidx[Sz(a)])]; n2 += v * v; }
        const double norm = std::sqrt(n2); if (!Fin(norm) || !Fin(rhs)) return GiStatus::NUMERICAL_FAIL;
        if (norm <= 1.0e-15) { if (rhs > 1.0e-12) return GiStatus::INFEASIBLE; continue; }
        for (int a = 0; a < nf; ++a) Cr[kN * Sz(mr) + Sz(a)] = prob.C[kN * Sz(r) + Sz(fidx[Sz(a)])] / norm;
        dr[Sz(mr)] = rhs / norm; rsc[Sz(mr)] = norm; orow[Sz(mr)] = r; ++mr;
    }
    if (nf == 0) {
        double cost = 0.0; uint8_t tight = 0u;
        for (int i = 0; i < n; ++i) { double hx = 0.0; for (int j = 0; j < n; ++j) hx += Hsym[kN * Sz(i) + Sz(j)] * x_full[Sz(j)]; cost += (0.5 * hx + prob.g[Sz(i)]) * x_full[Sz(i)]; }
        for (int r = 0; r < m; ++r) {
            double cx = 0.0, n2 = 0.0; for (int j = 0; j < n; ++j) { const double v = prob.C[kN * Sz(r) + Sz(j)]; cx += v * x_full[Sz(j)]; n2 += v * v; }
            const double sl = cx - prob.d[Sz(r)], sc = MaxD(1.0, std::sqrt(n2));
            if (sl < -1.0e-6 * sc) return GiStatus::INFEASIBLE; if (std::abs(sl) <= 1.0e-9 * sc) ++tight;
        }
        if (!Fin(cost)) return GiStatus::NUMERICAL_FAIL;
        out = {x_full, cost, 0.0, 0u, tight, static_cast<uint8_t>(n), 0u}; return GiStatus::OK;
    }
    std::array<double, kN * kN> Hr{}, L{}, J{}, R{}; std::array<double, kN> neg_gr{}, lor{}, hir{}, y{};
    for (int a = 0; a < nf; ++a) {
        const auto fa = Sz(fidx[Sz(a)]); lor[Sz(a)] = prob.lo[fa]; hir[Sz(a)] = prob.hi[fa]; double ga = prob.g[fa];
        for (int p = 0; p < n; ++p) if (pinned[Sz(p)] != 0u) ga += Hsym[kN * fa + Sz(p)] * x_full[Sz(p)];
        neg_gr[Sz(a)] = -ga; for (int b = 0; b < nf; ++b) Hr[kN * Sz(a) + Sz(b)] = Hsym[kN * fa + Sz(fidx[Sz(b)])];
    }
    if (!CholeskyAndInvUpper(nf, Hr, L, J) || !SolveLlt(nf, L, neg_gr, y)) return GiStatus::NUMERICAL_FAIL;
    double j_frob2 = 0.0; for (int i = 0; i < nf; ++i) for (int k = 0; k < nf; ++k) j_frob2 += J[kN * Sz(i) + Sz(k)] * J[kN * Sz(i) + Sz(k)];
    if (!Fin(j_frob2)) return GiStatus::NUMERICAL_FAIL;

    const int n_box = 2 * nf, n_tot = n_box + mr;
    auto slack = [&](int p, const std::array<double, kN>& v) noexcept -> double {
        if (p < nf) return v[Sz(p)] - lor[Sz(p)];
        if (p < n_box) return hir[Sz(p - nf)] - v[Sz(p - nf)];
        double s = -dr[Sz(p - n_box)]; for (int a = 0; a < nf; ++a) s += Cr[kN * Sz(p - n_box) + Sz(a)] * v[Sz(a)]; return s;
    };
    auto rhs_abs = [&](int p) noexcept -> double { return (p < nf) ? std::abs(lor[Sz(p)]) : ((p < n_box) ? std::abs(hir[Sz(p - nf)]) : std::abs(dr[Sz(p - n_box)])); };
    auto fill_d = [&](int p, std::array<double, kN>& d_out) noexcept {
        for (int k = 0; k < nf; ++k) {
            if (p < nf) d_out[Sz(k)] = J[kN * Sz(p) + Sz(k)];
            else if (p < n_box) d_out[Sz(k)] = -J[kN * Sz(p - nf) + Sz(k)];
            else { double s = 0.0; for (int a = 0; a < nf; ++a) s += J[kN * Sz(a) + Sz(k)] * Cr[kN * Sz(p - n_box) + Sz(a)]; d_out[Sz(k)] = s; }
        }
    };
    std::array<int, kN> act{}; std::array<double, kN> ud{}; std::array<uint8_t, 2u * kN + kM> in_act{};
    int q = 0; uint16_t iters = 0u; bool conv = false;
    while (true) {
        int enter = -1; double worst_sl = 0.0, y_inf = 1.0;
        for (int a = 0; a < nf; ++a) y_inf = MaxD(y_inf, std::abs(y[Sz(a)]));
        for (int p = 0; p < n_tot; ++p) {
            if (in_act[Sz(p)] != 0u) continue;
            const double sl = slack(p, y); if (!Fin(sl)) return GiStatus::NUMERICAL_FAIL;
            if (sl < -1.0e-11 * MaxD(y_inf, rhs_abs(p)) && (enter < 0 || sl < worst_sl - 1.0e-14 * MaxD(1.0, std::abs(worst_sl)))) { worst_sl = sl; enter = p; }
        }
        if (enter < 0) { conv = true; break; }
        double u_plus = 0.0;
        while (true) {
            if (iters >= prob.max_iters) return GiStatus::MAX_ITERS;
            ++iters; std::array<double, kN> dv{}, z{}, rv{}; fill_d(enter, dv);
            double dn2 = 0.0, d2n2 = 0.0, rmax = 0.0;
            for (int k = 0; k < nf; ++k) { if (!Fin(dv[Sz(k)])) return GiStatus::NUMERICAL_FAIL; dn2 += dv[Sz(k)] * dv[Sz(k)]; if (k >= q) d2n2 += dv[Sz(k)] * dv[Sz(k)]; }
            for (int i = 0; i < nf; ++i) { double zi = 0.0; for (int k = q; k < nf; ++k) zi += J[kN * Sz(i) + Sz(k)] * dv[Sz(k)]; z[Sz(i)] = zi; }
            if (q > 0) {
                double dmax = 1.0; for (int k = 0; k < q; ++k) dmax = MaxD(dmax, std::abs(R[kN * Sz(k) + Sz(k)]));
                for (int j = q - 1; j >= 0; --j) {
                    const double rjj = R[kN * Sz(j) + Sz(j)]; if (std::abs(rjj) <= 1.0e-15 * dmax) return GiStatus::NUMERICAL_FAIL;
                    double s = dv[Sz(j)]; for (int k = j + 1; k < q; ++k) s -= R[kN * Sz(j) + Sz(k)] * rv[Sz(k)];
                    rv[Sz(j)] = s / rjj; if (!Fin(rv[Sz(j)])) return GiStatus::NUMERICAL_FAIL; rmax = MaxD(rmax, std::abs(rv[Sz(j)]));
                }
            }
            double t1 = kInf; int drop_l = -1; const double rtol = 1.0e-13 * MaxD(1.0, rmax);
            for (int j = 0; j < q; ++j) if (rv[Sz(j)] > rtol) {
                const double ratio = MaxD(0.0, ud[Sz(j)] / rv[Sz(j)]), t_tol = 1.0e-14 * MaxD(1.0, Fin(t1) ? MinD(t1, ratio) : ratio);
                if (ratio < t1 - t_tol || (std::abs(ratio - t1) <= t_tol && (drop_l < 0 || act[Sz(j)] < act[Sz(drop_l)]))) { t1 = ratio; drop_l = j; }
            }
            const bool ldep = (q >= nf) || (d2n2 <= 1.0e-22 * dn2) || (d2n2 <= 1.0e-28 * MaxD(1.0, j_frob2));
            const double t2 = ldep ? kInf : MaxD(0.0, -slack(enter, y) / d2n2), t = MinD(t1, t2);
            if (!Fin(t)) return GiStatus::INFEASIBLE;
            if (!ldep && t > 0.0) for (int i = 0; i < nf; ++i) y[Sz(i)] += t * z[Sz(i)];
            for (int j = 0; j < q; ++j) ud[Sz(j)] = MaxD(0.0, ud[Sz(j)] - t * rv[Sz(j)]);
            u_plus += t;
            if (t2 <= t1 && !ldep) {
                for (int j = nf - 1; j > q; --j) {
                    const double a = dv[Sz(j - 1)], b = dv[Sz(j)]; if (b == 0.0) continue;
                    const double rho = std::hypot(a, b); if (!Fin(rho) || rho == 0.0) return GiStatus::NUMERICAL_FAIL;
                    RotateCols(nf, J, j - 1, j, a / rho, b / rho); dv[Sz(j - 1)] = rho; dv[Sz(j)] = 0.0;
                }
                if (!Fin(dv[Sz(q)]) || std::abs(dv[Sz(q)]) <= 1.0e-13 * std::sqrt(dn2)) return GiStatus::NUMERICAL_FAIL;
                for (int i = 0; i <= q; ++i) R[kN * Sz(i) + Sz(q)] = dv[Sz(i)];
                act[Sz(q)] = enter; ud[Sz(q)] = u_plus; in_act[Sz(enter)] = 1u; ++q; break;
            }
            if (drop_l < 0) return GiStatus::NUMERICAL_FAIL;
            in_act[Sz(act[Sz(drop_l)])] = 0u;
            for (int j = drop_l; j < q - 1; ++j) { act[Sz(j)] = act[Sz(j + 1)]; ud[Sz(j)] = ud[Sz(j + 1)]; for (int i = 0; i < q; ++i) R[kN * Sz(i) + Sz(j)] = R[kN * Sz(i) + Sz(j + 1)]; }
            for (int i = 0; i < q; ++i) R[kN * Sz(i) + Sz(q - 1)] = 0.0;
            const int qn = q - 1;
            for (int j = drop_l; j < qn; ++j) {
                const double a = R[kN * Sz(j) + Sz(j)], b = R[kN * Sz(j + 1) + Sz(j)]; if (b == 0.0) continue;
                const double rho = std::hypot(a, b); if (!Fin(rho) || rho == 0.0) return GiStatus::NUMERICAL_FAIL;
                const double c = a / rho, s = b / rho;
                for (int k = j; k < qn; ++k) { const double r1 = R[kN * Sz(j) + Sz(k)], r2 = R[kN * Sz(j + 1) + Sz(k)]; R[kN * Sz(j) + Sz(k)] = c * r1 + s * r2; R[kN * Sz(j + 1) + Sz(k)] = -s * r1 + c * r2; }
                R[kN * Sz(j + 1) + Sz(j)] = 0.0; RotateCols(nf, J, j, j + 1, c, s);
            }
            q = qn;
        }
    }
    if (!conv) return GiStatus::MAX_ITERS;
    if (q > 0) {
        std::array<double, kN> wr{}, yr{}, ur{}; bool ref_ok = true; double rdmax = 0.0, yri = 1.0;
        for (int k = 0; k < q; ++k) rdmax = MaxD(rdmax, std::abs(R[kN * Sz(k) + Sz(k)]));
        for (int j = 0; j < q && ref_ok; ++j) { const int p = act[Sz(j)]; double s = (p < nf) ? lor[Sz(p)] : ((p < n_box) ? -hir[Sz(p - nf)] : dr[Sz(p - n_box)]); for (int k = 0; k < j; ++k) s -= R[kN * Sz(k) + Sz(j)] * wr[Sz(k)]; const double rjj = R[kN * Sz(j) + Sz(j)]; if (std::abs(rjj) <= 1.0e-15 * MaxD(1.0, rdmax) || !Fin(s / rjj)) ref_ok = false; else wr[Sz(j)] = s / rjj; }
        for (int k = q; k < nf && ref_ok; ++k) { double s = 0.0; for (int a = 0; a < nf; ++a) s += J[kN * Sz(a) + Sz(k)] * neg_gr[Sz(a)]; if (!Fin(s)) ref_ok = false; else wr[Sz(k)] = s; }
        for (int a = 0; a < nf && ref_ok; ++a) { double s = 0.0; for (int k = 0; k < nf; ++k) s += J[kN * Sz(a) + Sz(k)] * wr[Sz(k)]; if (!Fin(s)) ref_ok = false; else { yr[Sz(a)] = s; yri = MaxD(yri, std::abs(s)); } }
        for (int j = q - 1; j >= 0 && ref_ok; --j) { double jg = 0.0; for (int a = 0; a < nf; ++a) jg += J[kN * Sz(a) + Sz(j)] * neg_gr[Sz(a)]; double s = wr[Sz(j)] - jg; for (int k = j + 1; k < q; ++k) s -= R[kN * Sz(j) + Sz(k)] * ur[Sz(k)]; const double uv = s / R[kN * Sz(j) + Sz(j)]; if (!Fin(uv) || uv < -1.0e-7 * MaxD(1.0, std::abs(jg))) ref_ok = false; else ur[Sz(j)] = MaxD(0.0, uv); }
        for (int a = 0; a < nf && ref_ok; ++a) if (yr[Sz(a)] < lor[Sz(a)] - 1.0e-9 || yr[Sz(a)] > hir[Sz(a)] + 1.0e-9) ref_ok = false;
        for (int r = 0; r < mr && ref_ok; ++r) { double cx = 0.0; for (int a = 0; a < nf; ++a) cx += Cr[kN * Sz(r) + Sz(a)] * yr[Sz(a)]; if (!Fin(cx) || cx < dr[Sz(r)] - 1.0e-7 * MaxD(yri, std::abs(dr[Sz(r)]))) ref_ok = false; }
        if (ref_ok) { y = yr; for (int j = 0; j < q; ++j) ud[Sz(j)] = ur[Sz(j)]; }
    }
    for (int a = 0; a < nf; ++a) { const auto fa = Sz(fidx[Sz(a)]); if (!Fin(y[Sz(a)]) || y[Sz(a)] < prob.lo[fa] - 1.0e-8 || y[Sz(a)] > prob.hi[fa] + 1.0e-8) return GiStatus::NUMERICAL_FAIL; x_full[fa] = ClampD(y[Sz(a)], prob.lo[fa], prob.hi[fa]); }
    double x_inf = 1.0; for (int i = 0; i < n; ++i) x_inf = MaxD(x_inf, std::abs(x_full[Sz(i)]));
    for (int r = 0; r < m; ++r) {
        double cx = 0.0, n2 = 0.0; for (int j = 0; j < n; ++j) { const double v = prob.C[kN * Sz(r) + Sz(j)]; cx += v * x_full[Sz(j)]; n2 += v * v; }
        if (!Fin(cx) || cx < prob.d[Sz(r)] - 1.0e-6 * MaxD(1.0, MaxD(std::sqrt(n2) * x_inf, std::abs(prob.d[Sz(r)])))) return GiStatus::NUMERICAL_FAIL;
    }
    std::array<double, kN> grad{}; double cost = 0.0, g_sc = 1.0, hx_abs = 0.0, comp = 0.0, kkt = 0.0;
    for (int i = 0; i < n; ++i) {
        double hx = 0.0, ha = 0.0; for (int j = 0; j < n; ++j) { const double term = Hsym[kN * Sz(i) + Sz(j)] * x_full[Sz(j)]; hx += term; ha += std::abs(term); }
        grad[Sz(i)] = hx + prob.g[Sz(i)]; cost += (0.5 * hx + prob.g[Sz(i)]) * x_full[Sz(i)]; g_sc = MaxD(g_sc, std::abs(hx) + std::abs(prob.g[Sz(i)])); hx_abs = MaxD(hx_abs, ha);
    }
    uint8_t act_cbf = 0u, act_box = static_cast<uint8_t>(n - nf);
    for (int j = 0; j < q; ++j) {
        const int p = act[Sz(j)]; const double lr = ud[Sz(j)]; if (!Fin(lr) || lr < -1.0e-9 * g_sc) return GiStatus::NUMERICAL_FAIL;
        if (p < nf) { const auto fa = Sz(fidx[Sz(p)]); grad[fa] -= lr; comp = MaxD(comp, std::abs(lr * (x_full[fa] - prob.lo[fa]))); ++act_box; }
        else if (p < n_box) { const auto fa = Sz(fidx[Sz(p - nf)]); grad[fa] += lr; comp = MaxD(comp, std::abs(lr * (prob.hi[fa] - x_full[fa]))); ++act_box; }
        else {
            const auto um = Sz(p - n_box), ur = Sz(orow[um]); const double lam = lr / rsc[um]; double cx = 0.0;
            for (int i = 0; i < n; ++i) { const double cij = prob.C[kN * ur + Sz(i)]; grad[Sz(i)] -= lam * cij; cx += cij * x_full[Sz(i)]; }
            comp = MaxD(comp, std::abs(lam * (cx - prob.d[ur]))); ++act_cbf;
        }
    }
    for (int a = 0; a < nf; ++a) kkt = MaxD(kkt, std::abs(grad[Sz(fidx[Sz(a)])]));
    if (!Fin(cost) || !Fin(kkt) || !Fin(comp) || kkt > 1.0e-5 * g_sc + 1.0e-13 * hx_abs || comp > 1.0e-5 * g_sc * x_inf) return GiStatus::NUMERICAL_FAIL;
    out = {x_full, cost, kkt, iters, act_cbf, act_box, static_cast<uint8_t>((q == 0 && nf == n) ? 1u : 0u)};
    return GiStatus::OK;
}
}  // namespace robotcore::kinematics::detail
