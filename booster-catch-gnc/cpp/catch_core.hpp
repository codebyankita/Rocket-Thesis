// Chapter 20: C++ port of the classical catch guidance core (guidance law C) and the
// pseudo-inverse thrust allocation of Chapter 14. Header-only, no heap allocation, no exceptions.
// Mirrors guidance/catch_classical.py (Poly), simulator/campaign.py (Tracker) and
// control/allocation.py (allocate_pinv_clip, 3 engines, rows of W_ATT >= 0.5).
#pragma once
#include <array>
#include <cmath>

namespace catchcore {
using V3 = std::array<double, 3>;
constexpr double G0 = 9.80665;

// ---- small dense solves (Gaussian elimination with partial pivoting) --------------------------
template <int N>
inline bool solve(std::array<std::array<double, N>, N> A, std::array<double, N>& b) {
  for (int k = 0; k < N; ++k) {
    int p = k;
    for (int i = k + 1; i < N; ++i) if (std::fabs(A[i][k]) > std::fabs(A[p][k])) p = i;
    if (std::fabs(A[p][k]) < 1e-300) return false;
    std::swap(A[k], A[p]); std::swap(b[k], b[p]);
    for (int i = k + 1; i < N; ++i) {
      double f = A[i][k] / A[k][k];
      for (int j = k; j < N; ++j) A[i][j] -= f * A[k][j];
      b[i] -= f * b[k];
    }
  }
  for (int k = N - 1; k >= 0; --k) {
    for (int j = k + 1; j < N; ++j) b[k] -= A[k][j] * b[j];
    b[k] /= A[k][k];
  }
  return true;
}

// ---- quintic segment then constant-velocity descent (Poly) ------------------------------------
struct Poly {
  double t0 = 0, t1 = 0;
  std::array<V3, 6> c{};
  V3 p1{}, v1{};
  void plan(double t0_, const V3& p0, const V3& v0, const V3& a0, double t1_, const V3& pf, const V3& vf) {
    t0 = t0_; t1 = t1_; p1 = pf; v1 = vf;
    double T = std::fmax(t1 - t0, 0.5);
    std::array<std::array<double, 6>, 6> M{{{1, 0, 0, 0, 0, 0}, {0, 1, 0, 0, 0, 0}, {0, 0, 2, 0, 0, 0},
        {1, T, T * T, T * T * T, T * T * T * T, T * T * T * T * T},
        {0, 1, 2 * T, 3 * T * T, 4 * T * T * T, 5 * T * T * T * T},
        {0, 0, 2, 6 * T, 12 * T * T, 20 * T * T * T}}};
    for (int k = 0; k < 3; ++k) {
      std::array<double, 6> b{p0[k], v0[k], a0[k], pf[k], vf[k], 0.0};
      solve<6>(M, b);
      for (int i = 0; i < 6; ++i) c[i][k] = b[i];
    }
  }
  void eval(double t, V3& p, V3& v, V3& a) const {
    if (t >= t1) { for (int k = 0; k < 3; ++k) { p[k] = p1[k] + v1[k] * (t - t1); v[k] = v1[k]; a[k] = 0; } return; }
    double s = t - t0;
    for (int k = 0; k < 3; ++k) {
      p[k] = c[0][k] + s * (c[1][k] + s * (c[2][k] + s * (c[3][k] + s * (c[4][k] + s * c[5][k]))));
      v[k] = c[1][k] + s * (2 * c[2][k] + s * (3 * c[3][k] + s * (4 * c[4][k] + s * 5 * c[5][k])));
      a[k] = 2 * c[2][k] + s * (6 * c[3][k] + s * (12 * c[4][k] + s * 20 * c[5][k]));
    }
  }
};

// ---- Chapter 16 translation tracker with disturbance observer ----------------------------------
struct Tracker {
  V3 kp{}, kd{}, ki{};
  double fb_scale = 1.0, dob_tau = 1.0, tan_tilt = 0.0;
  V3 integ{}, d_hat{};
  void update_dob(const V3& a_meas, const V3& a_eng, double dt) {
    if (dob_tau > 0) for (int k = 0; k < 3; ++k) d_hat[k] += (dt / (dt + dob_tau)) * ((a_meas[k] - a_eng[k]) - d_hat[k]);
  }
  V3 command(const V3& pr, const V3& vr, const V3& ar, const V3& ph, const V3& vh, double m, double dt) {
    V3 e, F;
    for (int k = 0; k < 3; ++k) {
      e[k] = pr[k] - ph[k];
      double fb = kp[k] * e[k] + kd[k] * (vr[k] - vh[k]) + ki[k] * integ[k];
      double a_cmd = ar[k] + fb_scale * fb - d_hat[k];
      double g = (k == 0) ? -G0 : 0.0;
      F[k] = m * (a_cmd - g);
    }
    double up = F[0], lat = std::sqrt(F[1] * F[1] + F[2] * F[2]);
    double lim = tan_tilt * std::fmax(up, 1.0);
    if (lat > lim) { F[1] *= lim / lat; F[2] *= lim / lat; }
    else for (int k = 0; k < 3; ++k) integ[k] += e[k] * dt;
    return F;
  }
};

// ---- pseudo-inverse allocation for 3 engines, 4 wrench rows (Fx, Mx, My, Mz) --------------------
struct Alloc3 {
  std::array<std::array<double, 9>, 4> A{};   // scaled rows of B (rows 0,3,4,5), all engines on
  double sc[4]{};                              // row scaling 1/S
  void init(const double yz[3][2], double l, double u_max, double l_ref) {
    double S[4] = {u_max, u_max * l_ref, u_max * l_ref, u_max * l_ref};
    for (int r = 0; r < 4; ++r) sc[r] = 1.0 / S[r];
    for (int i = 0; i < 3; ++i) {
      double rr[3] = {-l, yz[i][0], yz[i][1]};
      for (int j = 0; j < 3; ++j) {            // unit force along axis j for engine i -> column j*3+i
        double e[3] = {0, 0, 0}; e[j] = 1.0;
        double M[3] = {rr[1] * e[2] - rr[2] * e[1], rr[2] * e[0] - rr[0] * e[2], rr[0] * e[1] - rr[1] * e[0]};
        int col = j * 3 + i;
        A[0][col] = e[0] * sc[0];
        for (int m = 0; m < 3; ++m) A[1 + m][col] = M[m] * sc[1 + m];
      }
    }
  }
  // d = full 6-wrench; returns [u1..u3, v1..v3, w1..w3]
  std::array<double, 9> run(const double d[6], double u_min, double u_max, double tan_d) const {
    double ds[4] = {d[0] * sc[0], d[3] * sc[1], d[4] * sc[2], d[5] * sc[3]};
    std::array<std::array<double, 4>, 4> AAt{};
    for (int r = 0; r < 4; ++r) for (int s = 0; s < 4; ++s) { double acc = 0; for (int c = 0; c < 9; ++c) acc += A[r][c] * A[s][c]; AAt[r][s] = acc; }
    std::array<double, 4> y{ds[0], ds[1], ds[2], ds[3]};
    solve<4>(AAt, y);
    std::array<double, 9> x{};
    for (int c = 0; c < 9; ++c) { double acc = 0; for (int r = 0; r < 4; ++r) acc += A[r][c] * y[r]; x[c] = acc; }
    for (int i = 0; i < 3; ++i) {
      double u = std::fmin(std::fmax(x[i], u_min), u_max);
      x[i] = u;
      x[3 + i] = std::fmin(std::fmax(x[3 + i], -tan_d * u), tan_d * u);
      x[6 + i] = std::fmin(std::fmax(x[6 + i], -tan_d * u), tan_d * u);
    }
    return x;
  }
};
}  // namespace catchcore
