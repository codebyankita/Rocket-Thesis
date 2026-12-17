// Chapter 20: (1) equivalence test against the Python reference (reads test vectors on stdin),
// (2) timing of one 100 Hz cycle of guidance law C (reference evaluation, tracker, allocation,
// with a replan every 100th cycle). Build: g++ -O2 -std=c++17 bench.cpp -o bench
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>
#include "catch_core.hpp"
using namespace catchcore;

static V3 rd3(std::istream& s) { V3 v; s >> v[0] >> v[1] >> v[2]; return v; }

int test_mode() {
  std::string tag;
  std::cout.precision(17);
  while (std::cin >> tag) {
    if (tag == "Q") {
      double t0, t1, te; t0 = 0; std::cin >> t0; V3 p0 = rd3(std::cin), v0 = rd3(std::cin), a0 = rd3(std::cin);
      std::cin >> t1; V3 pf = rd3(std::cin), vf = rd3(std::cin); std::cin >> te;
      Poly P; P.plan(t0, p0, v0, a0, t1, pf, vf); V3 p, v, a; P.eval(te, p, v, a);
      std::cout << "Q"; for (auto x : {p, v, a}) for (double y : x) std::cout << ' ' << y; std::cout << '\n';
    } else if (tag == "T") {
      Tracker T; T.kp = rd3(std::cin); T.kd = rd3(std::cin); T.ki = rd3(std::cin); std::cin >> T.fb_scale >> T.tan_tilt;
      T.integ = rd3(std::cin); T.d_hat = rd3(std::cin);
      V3 pr = rd3(std::cin), vr = rd3(std::cin), ar = rd3(std::cin), ph = rd3(std::cin), vh = rd3(std::cin);
      double m, dt; std::cin >> m >> dt;
      V3 F = T.command(pr, vr, ar, ph, vh, m, dt);
      std::cout << "T"; for (double y : F) std::cout << ' ' << y; for (double y : T.integ) std::cout << ' ' << y; std::cout << '\n';
    } else if (tag == "A") {
      double yz[3][2]; for (auto& r : yz) std::cin >> r[0] >> r[1];
      double l, umax, lref, umin, tand, d[6]; std::cin >> l >> umax >> lref; for (double& x : d) std::cin >> x; std::cin >> umin >> tand;
      Alloc3 Al; Al.init(yz, l, umax, lref); auto x = Al.run(d, umin, umax, tand);
      std::cout << "A"; for (double y : x) std::cout << ' ' << y; std::cout << '\n';
    }
  }
  return 0;
}

int time_mode(long n) {
  Poly P; Tracker T; Alloc3 Al;
  const double yz[3][2] = {{0.0, 1.4}, {-1.2124, -0.7}, {1.2124, -0.7}};
  Al.init(yz, 25.0, 2452e3, 25.0);
  T.kp = {0.36, 0.0114, 0.0114}; T.kd = {1.29, 0.155, 0.155}; T.ki = {0.0324, 1.4e-4, 1.4e-4}; T.tan_tilt = std::tan(10 * M_PI / 180);
  V3 pf{1.8, 0, 0}, vf{-0.2, 0, 0}, p{1200, 30, -20}, v{-60, 1, 0.5}, a{2, 0, 0};
  P.plan(0, p, v, a, 23.0, pf, vf);
  std::vector<double> ts(n);
  volatile double sink = 0;
  for (long k = 0; k < n; ++k) {
    double t = 0.01 * (k % 2500);
    auto t_a = std::chrono::steady_clock::now();
    if (k % 100 == 0) { V3 pr, vr, ar; P.eval(t, pr, vr, ar); P.plan(t, pr, vr, ar, 23.0, pf, vf); }
    V3 pr, vr, ar; P.eval(t, pr, vr, ar);
    T.update_dob(ar, ar, 0.01);
    V3 F = T.command(pr, vr, ar, p, v, 2.0e5, 0.01);
    double d[6] = {std::sqrt(F[0] * F[0] + F[1] * F[1] + F[2] * F[2]), 0, 0, 1e5, 2e5, -1e5};
    auto x = Al.run(d, 0.4 * 2452e3, 2452e3, std::tan(15 * M_PI / 180));
    auto t_b = std::chrono::steady_clock::now();
    sink = sink + x[0];
    ts[k] = std::chrono::duration<double, std::micro>(t_b - t_a).count();
  }
  std::vector<double> s = ts; std::sort(s.begin(), s.end());
  auto q = [&](double f) { return s[std::min<long>(n - 1, (long)(f * n))]; };
  std::printf("{\"n\": %ld, \"median_us\": %.4f, \"p99_us\": %.4f, \"p9999_us\": %.4f, \"max_us\": %.4f}\n", n, q(0.5), q(0.99), q(0.9999), s[n - 1]);
  return 0;
}

int main(int argc, char** argv) {
  if (argc > 1 && std::strcmp(argv[1], "time") == 0) return time_mode(argc > 2 ? std::atol(argv[2]) : 1000000);
  return test_mode();
}
