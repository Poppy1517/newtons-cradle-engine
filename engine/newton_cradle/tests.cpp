#include "cradle.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace {

int g_failed = 0;

void report(const std::string& name, bool ok, const std::string& detail) {
  std::cout << (ok ? "[PASS] " : "[FAIL] ") << name << " — " << detail << "\n";
  if (!ok) {
    ++g_failed;
  }
}

double max_relative_energy_drift(const std::vector<cradle::Sample>& samples) {
  if (samples.empty() || samples.front().total_energy <= 0.0) {
    return 0.0;
  }
  const double e0 = samples.front().total_energy;
  double max_drift = 0.0;
  for (const cradle::Sample& s : samples) {
    const double d = std::abs(s.total_energy - e0) / e0;
    if (!std::isfinite(d)) {
      return std::numeric_limits<double>::infinity();
    }
    max_drift = std::max(max_drift, d);
  }
  return max_drift;
}

void test_static_equilibrium() {
  cradle::PhysicsParams p;
  cradle::SimConfig cfg;
  cfg.pulled_balls = 0;
  cfg.t_end = 1.0;

  const auto samples = cradle::simulate(p, cfg);
  double max_theta = 0.0;
  double max_omega = 0.0;
  bool all_finite = true;
  for (const auto& s : samples) {
    for (int i = 0; i < p.ball_count; ++i) {
      if (!std::isfinite(s.theta[i]) || !std::isfinite(s.omega[i])) {
        all_finite = false;
      }
      max_theta = std::max(max_theta, std::abs(s.theta[i]));
      max_omega = std::max(max_omega, std::abs(s.omega[i]));
    }
  }
  const bool ok = all_finite && max_theta < 1.0e-12 && max_omega < 1.0e-12;
  std::ostringstream detail;
  detail << "max|theta|=" << max_theta << ", max|omega|=" << max_omega;
  report("static_equilibrium", ok, detail.str());
}

void test_energy_conservation_and_integrators() {
  cradle::PhysicsParams p;
  p.restitution = 1.0;
  p.hinge_damping = 0.0;
  p.air_drag = 0.0;

  cradle::SimConfig cfg;
  cfg.pulled_balls = 1;
  cfg.left_angle_deg = 30.0;
  cfg.t_end = 2.0;
  cfg.dt = 5.0e-6;
  cfg.sample_dt = 0.002;

  cfg.integrator = cradle::Integrator::ExplicitEuler;
  const auto res_explicit = cradle::simulate(p, cfg);
  const double drift_explicit = max_relative_energy_drift(res_explicit);

  cfg.integrator = cradle::Integrator::SymplecticEuler;
  const auto res_symplectic = cradle::simulate(p, cfg);
  const double drift_symplectic = max_relative_energy_drift(res_symplectic);
  const double e0 = res_symplectic.front().total_energy;
  const double final_symplectic = std::abs(res_symplectic.back().total_energy - e0) / e0;

  cfg.integrator = cradle::Integrator::VelocityVerlet;
  const auto res_verlet = cradle::simulate(p, cfg);
  const double drift_verlet = max_relative_energy_drift(res_verlet);

  cfg.integrator = cradle::Integrator::RK4;
  const auto res_rk4 = cradle::simulate(p, cfg);
  const double drift_rk4 = max_relative_energy_drift(res_rk4);

  // Explicit Euler diverges severely across stiff contacts;
  // Symplectic Euler exhibits bounded O(w*dt) oscillation during impact (< 5e-3)
  // and tiny net drift between impacts; Verlet & RK4 stay < 1e-3 throughout.
  const bool ok = (drift_symplectic < 5.0e-3) &&
                  (final_symplectic < 1.0e-3) &&
                  (drift_verlet < 1.0e-3) &&
                  (drift_rk4 < 1.0e-3) &&
                  (drift_explicit > 50.0 * drift_symplectic) &&
                  (drift_explicit > drift_verlet) &&
                  (drift_explicit > drift_rk4);

  std::ostringstream detail;
  detail << std::scientific << std::setprecision(3)
         << "max|dE|/E0: explicit=" << drift_explicit
         << ", symplectic=" << drift_symplectic
         << " (final=" << final_symplectic << ")"
         << ", verlet=" << drift_verlet
         << ", rk4=" << drift_rk4;
  report("ideal_energy_conservation", ok, detail.str());
}

void test_momentum_transfer_and_health() {
  cradle::PhysicsParams p;
  cradle::SimConfig cfg;
  cfg.pulled_balls = 1;
  cfg.left_angle_deg = 30.0;
  cfg.t_end = 2.0;

  const auto samples = cradle::simulate(p, cfg);
  bool all_finite = !samples.empty();
  double max_right_deg = 0.0;
  double max_mid_deg = 0.0;
  double peak_force = 0.0;

  for (const auto& s : samples) {
    if (!std::isfinite(s.kinetic) || !std::isfinite(s.potential) ||
        !std::isfinite(s.total_energy) || !std::isfinite(s.max_contact_force)) {
      all_finite = false;
    }
    peak_force = std::max(peak_force, s.max_contact_force);
    for (int i = 0; i < p.ball_count; ++i) {
      if (!std::isfinite(s.theta[i]) || !std::isfinite(s.omega[i])) {
        all_finite = false;
      }
    }
    max_right_deg = std::max(max_right_deg, std::abs(s.theta[p.ball_count - 1]) * 180.0 / cradle::kPi);
    for (int i = 1; i < p.ball_count - 1; ++i) {
      max_mid_deg = std::max(max_mid_deg, std::abs(s.theta[i]) * 180.0 / cradle::kPi);
    }
  }

  const bool ok = all_finite && max_right_deg > 25.0 && max_mid_deg < 6.0 && peak_force > 10.0;
  std::ostringstream detail;
  detail << std::fixed << std::setprecision(2)
         << "finite=" << (all_finite ? "yes" : "no")
         << ", max|right|=" << max_right_deg << " deg"
         << ", max|mid|=" << max_mid_deg << " deg"
         << ", peakF=" << peak_force << " N";
  report("momentum_transfer_and_health", ok, detail.str());
}

void test_dissipative_energy_decay() {
  cradle::PhysicsParams p;  // e = 0.95, hinge damping + air drag enabled
  cradle::SimConfig cfg;
  cfg.t_end = 4.0;

  const auto samples = cradle::simulate(p, cfg);
  const double e0 = samples.front().total_energy;
  const double e_end = samples.back().total_energy;
  const bool ok = !samples.empty() && std::isfinite(e_end) && e_end < e0;

  std::ostringstream detail;
  detail << std::fixed << std::setprecision(6)
         << "E0=" << e0 << " J, E_end=" << e_end
         << " J (ratio=" << (e_end / e0) << ")";
  report("dissipative_energy_decay", ok, detail.str());
}

}  // namespace

int main() {
  std::cout << "Running Newton's cradle physics unit tests...\n";
  test_static_equilibrium();
  test_energy_conservation_and_integrators();
  test_momentum_transfer_and_health();
  test_dissipative_energy_decay();

  if (g_failed == 0) {
    std::cout << "All 4 tests passed.\n";
    return 0;
  }
  std::cerr << g_failed << " test(s) failed.\n";
  return 1;
}
