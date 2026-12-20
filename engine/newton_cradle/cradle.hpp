// Five-ball Newton's cradle — parameterized soft-contact engine with
// switchable numerical integrators and energy/contact diagnostics.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace cradle {

constexpr double kPi = 3.14159265358979323846;

enum class Integrator {
  ExplicitEuler,
  SymplecticEuler,
  VelocityVerlet,
  RK4,
};

inline const char* integrator_name(Integrator ig) {
  switch (ig) {
    case Integrator::ExplicitEuler:
      return "explicit";
    case Integrator::SymplecticEuler:
      return "symplectic";
    case Integrator::VelocityVerlet:
      return "verlet";
    case Integrator::RK4:
      return "rk4";
  }
  return "symplectic";
}

inline const char* integrator_label(Integrator ig) {
  switch (ig) {
    case Integrator::ExplicitEuler:
      return "Explicit Euler";
    case Integrator::SymplecticEuler:
      return "Symplectic Euler";
    case Integrator::VelocityVerlet:
      return "Velocity Verlet";
    case Integrator::RK4:
      return "RK4";
  }
  return "Symplectic Euler";
}

inline bool parse_integrator(const std::string& s, Integrator& out) {
  if (s == "explicit" || s == "explicit_euler" || s == "euler") {
    out = Integrator::ExplicitEuler;
    return true;
  }
  if (s == "symplectic" || s == "symplectic_euler" || s == "semi_implicit") {
    out = Integrator::SymplecticEuler;
    return true;
  }
  if (s == "verlet" || s == "velocity_verlet") {
    out = Integrator::VelocityVerlet;
    return true;
  }
  if (s == "rk4") {
    out = Integrator::RK4;
    return true;
  }
  return false;
}

struct PhysicsParams {
  int ball_count = 5;
  double length = 0.5;                // m, hinge to ball center
  double radius = 0.01;               // m
  double mass = 0.2;                  // kg
  double gravity = 9.81;              // m/s^2
  double rest_gap = 1.0e-4;           // m (0.1 mm clearance to prevent preload)
  double contact_stiffness = 5.0e6;   // N/m
  double restitution = 0.95;          // [0, 1]; 1.0 => zero contact damping
  double hinge_damping = 2.0e-4;      // N·m·s/rad
  double air_drag = 5.0e-4;           // N·s/m

  double pivot_spacing() const { return 2.0 * radius + rest_gap; }

  double pivot_x(int i) const {
    return (i - (ball_count - 1) / 2.0) * pivot_spacing();
  }

  double inertia() const { return mass * length * length; }

  double contact_damping() const {
    if (restitution >= 1.0) {
      return 0.0;
    }
    const double e = std::max(restitution, 1.0e-6);
    const double effective_mass = 0.5 * mass;
    const double ln_e = std::log(e);
    return -2.0 * ln_e * std::sqrt(contact_stiffness * effective_mass) /
           std::sqrt(kPi * kPi + ln_e * ln_e);
  }
};

struct Ball {
  double theta = 0.0;  // rad; 0 = hanging straight down, +theta swings toward -x
  double omega = 0.0;  // rad/s
};

using State = std::vector<Ball>;

struct SimConfig {
  double dt = 5.0e-6;         // s, fixed physics sub-step
  double t_end = 4.0;         // s
  double sample_dt = 0.002;   // s
  int pulled_balls = 1;       // number of leftmost balls initially lifted
  bool symmetric = false;     // if true, lift ball 0 (+angle) and ball N-1 (-angle)
  double left_angle_deg = 30.0;
  Integrator integrator = Integrator::SymplecticEuler;
};

struct Sample {
  double t = 0.0;
  std::vector<double> theta;
  std::vector<double> omega;
  std::vector<double> x;
  std::vector<double> z;
  double kinetic = 0.0;
  double potential = 0.0;
  double contact_potential = 0.0;
  double total_energy = 0.0;
  double max_contact_force = 0.0;  // N, peak contact force since previous sample
};

inline void ball_position(const Ball& b, int i, const PhysicsParams& p,
                          double& x, double& z) {
  x = p.pivot_x(i) - p.length * std::sin(b.theta);
  z = -p.length * std::cos(b.theta);
}

inline void ball_velocity(const Ball& b, const PhysicsParams& p,
                          double& vx, double& vz) {
  vx = -p.length * b.omega * std::cos(b.theta);
  vz = p.length * b.omega * std::sin(b.theta);
}

inline double kinetic_energy(const State& balls, const PhysicsParams& p) {
  double ke = 0.0;
  for (const Ball& b : balls) {
    const double v = p.length * b.omega;
    ke += 0.5 * p.mass * v * v;
  }
  return ke;
}

inline double potential_energy(const State& balls, const PhysicsParams& p) {
  double pe = 0.0;
  for (std::size_t i = 0; i < balls.size(); ++i) {
    pe += p.mass * p.gravity * p.length * (1.0 - std::cos(balls[i].theta));
  }
  return pe;
}

inline double contact_potential_energy(const State& balls, const PhysicsParams& p) {
  double ce = 0.0;
  const double min_dist = 2.0 * p.radius;
  const int n = static_cast<int>(balls.size());
  for (int i = 0; i < n - 1; ++i) {
    double ax = 0.0, az = 0.0, bx = 0.0, bz = 0.0;
    ball_position(balls[i], i, p, ax, az);
    ball_position(balls[i + 1], i + 1, p, bx, bz);
    const double dx = bx - ax;
    const double dz = bz - az;
    const double dist = std::sqrt(dx * dx + dz * dz);
    if (dist < min_dist) {
      const double delta = min_dist - dist;
      ce += 0.5 * p.contact_stiffness * delta * delta;
    }
  }
  return ce;
}

// tau_y = r_z F_x - r_x F_z for r from hinge to ball center.
inline double torque_from_force(const Ball& b, const PhysicsParams& p,
                                double fx, double fz) {
  const double rx = -p.length * std::sin(b.theta);
  const double rz = -p.length * std::cos(b.theta);
  return rz * fx - rx * fz;
}

inline void compute_accelerations(const std::vector<double>& theta,
                                  const std::vector<double>& omega,
                                  const PhysicsParams& p,
                                  std::vector<double>& torque,
                                  std::vector<double>& alpha,
                                  double& max_contact_force) {
  const int n = p.ball_count;
  std::fill(torque.begin(), torque.end(), 0.0);
  max_contact_force = 0.0;

  const double c = p.contact_damping();
  const double min_dist = 2.0 * p.radius;
  const double L = p.length;

  for (int i = 0; i < n - 1; ++i) {
    const double sa = std::sin(theta[i]);
    const double ca = std::cos(theta[i]);
    const double sb = std::sin(theta[i + 1]);
    const double cb = std::cos(theta[i + 1]);

    const double ax = p.pivot_x(i) - L * sa;
    const double az = -L * ca;
    const double bx = p.pivot_x(i + 1) - L * sb;
    const double bz = -L * cb;

    const double dx = bx - ax;
    const double dz = bz - az;
    const double dist = std::sqrt(dx * dx + dz * dz);
    if (dist >= min_dist || dist < 1.0e-15) {
      continue;
    }

    const double nx = dx / dist;
    const double nz = dz / dist;
    const double delta = min_dist - dist;  // penetration > 0

    const double avx = -L * omega[i] * ca;
    const double avz = L * omega[i] * sa;
    const double bvx = -L * omega[i + 1] * cb;
    const double bvz = L * omega[i + 1] * sb;

    // v_rel_n = (vb - va) . n; penetration rate delta_dot = -v_rel_n
    const double v_rel_n = (bvx - avx) * nx + (bvz - avz) * nz;
    const double delta_dot = -v_rel_n;

    // Unilateral spring-damper (no tensile attraction).
    const double f_mag = p.contact_stiffness * delta + c * delta_dot;
    if (f_mag <= 0.0) {
      continue;
    }
    if (f_mag > max_contact_force) {
      max_contact_force = f_mag;
    }

    const double fax = -f_mag * nx;
    const double faz = -f_mag * nz;
    const double fbx = f_mag * nx;
    const double fbz = f_mag * nz;

    torque[i] += (-L * ca) * fax - (-L * sa) * faz;
    torque[i + 1] += (-L * cb) * fbx - (-L * sb) * fbz;
  }

  const double inv_inertia = 1.0 / p.inertia();
  const double g_over_L = p.gravity / L;

  for (int i = 0; i < n; ++i) {
    const double sa = std::sin(theta[i]);
    const double ca = std::cos(theta[i]);
    double tau_air = 0.0;
    if (p.air_drag > 0.0) {
      const double vx = -L * omega[i] * ca;
      const double vz = L * omega[i] * sa;
      const double fx = -p.air_drag * vx;
      const double fz = -p.air_drag * vz;
      tau_air = (-L * ca) * fx - (-L * sa) * fz;
    }
    const double tau_hinge = -p.hinge_damping * omega[i];
    alpha[i] = -g_over_L * sa + (torque[i] + tau_air + tau_hinge) * inv_inertia;
  }
}

struct StepScratch {
  std::vector<double> theta;
  std::vector<double> omega;
  std::vector<double> torque;
  std::vector<double> a0;
  std::vector<double> a1;
  std::vector<double> tmp_theta;
  std::vector<double> tmp_omega;
  std::vector<double> k1t, k1w, k2t, k2w, k3t, k3w, k4t, k4w;

  explicit StepScratch(int n)
      : theta(n), omega(n), torque(n), a0(n), a1(n),
        tmp_theta(n), tmp_omega(n),
        k1t(n), k1w(n), k2t(n), k2w(n), k3t(n), k3w(n), k4t(n), k4w(n) {}

  void ensure_size(int n) {
    if (static_cast<int>(theta.size()) != n) {
      *this = StepScratch(n);
    }
  }
};

inline double step(State& balls, const PhysicsParams& p, double dt,
                   Integrator integrator, StepScratch& sc) {
  const int n = p.ball_count;
  sc.ensure_size(n);

  for (int i = 0; i < n; ++i) {
    sc.theta[i] = balls[i].theta;
    sc.omega[i] = balls[i].omega;
  }

  double peak_force = 0.0;

  switch (integrator) {
    case Integrator::ExplicitEuler: {
      compute_accelerations(sc.theta, sc.omega, p, sc.torque, sc.a0, peak_force);
      for (int i = 0; i < n; ++i) {
        balls[i].theta = sc.theta[i] + sc.omega[i] * dt;
        balls[i].omega = sc.omega[i] + sc.a0[i] * dt;
      }
      break;
    }

    case Integrator::SymplecticEuler: {
      compute_accelerations(sc.theta, sc.omega, p, sc.torque, sc.a0, peak_force);
      for (int i = 0; i < n; ++i) {
        balls[i].omega = sc.omega[i] + sc.a0[i] * dt;
        balls[i].theta = sc.theta[i] + balls[i].omega * dt;
      }
      break;
    }

    case Integrator::VelocityVerlet: {
      double f0 = 0.0;
      double f1 = 0.0;
      compute_accelerations(sc.theta, sc.omega, p, sc.torque, sc.a0, f0);
      for (int i = 0; i < n; ++i) {
        sc.tmp_theta[i] = sc.theta[i] + sc.omega[i] * dt + 0.5 * sc.a0[i] * dt * dt;
        sc.tmp_omega[i] = sc.omega[i] + sc.a0[i] * dt;
      }
      compute_accelerations(sc.tmp_theta, sc.tmp_omega, p, sc.torque, sc.a1, f1);
      for (int i = 0; i < n; ++i) {
        balls[i].theta = sc.tmp_theta[i];
        balls[i].omega = sc.omega[i] + 0.5 * (sc.a0[i] + sc.a1[i]) * dt;
      }
      peak_force = std::max(f0, f1);
      break;
    }

    case Integrator::RK4: {
      double f1 = 0.0, f2 = 0.0, f3 = 0.0, f4 = 0.0;
      compute_accelerations(sc.theta, sc.omega, p, sc.torque, sc.k1w, f1);
      for (int i = 0; i < n; ++i) {
        sc.k1t[i] = sc.omega[i];
        sc.tmp_theta[i] = sc.theta[i] + 0.5 * dt * sc.k1t[i];
        sc.tmp_omega[i] = sc.omega[i] + 0.5 * dt * sc.k1w[i];
      }

      compute_accelerations(sc.tmp_theta, sc.tmp_omega, p, sc.torque, sc.k2w, f2);
      for (int i = 0; i < n; ++i) {
        sc.k2t[i] = sc.tmp_omega[i];
        sc.tmp_theta[i] = sc.theta[i] + 0.5 * dt * sc.k2t[i];
        sc.tmp_omega[i] = sc.omega[i] + 0.5 * dt * sc.k2w[i];
      }

      compute_accelerations(sc.tmp_theta, sc.tmp_omega, p, sc.torque, sc.k3w, f3);
      for (int i = 0; i < n; ++i) {
        sc.k3t[i] = sc.tmp_omega[i];
        sc.tmp_theta[i] = sc.theta[i] + dt * sc.k3t[i];
        sc.tmp_omega[i] = sc.omega[i] + dt * sc.k3w[i];
      }

      compute_accelerations(sc.tmp_theta, sc.tmp_omega, p, sc.torque, sc.k4w, f4);
      for (int i = 0; i < n; ++i) {
        sc.k4t[i] = sc.tmp_omega[i];
        balls[i].theta = sc.theta[i] +
                         (dt / 6.0) * (sc.k1t[i] + 2.0 * sc.k2t[i] +
                                       2.0 * sc.k3t[i] + sc.k4t[i]);
        balls[i].omega = sc.omega[i] +
                         (dt / 6.0) * (sc.k1w[i] + 2.0 * sc.k2w[i] +
                                       2.0 * sc.k3w[i] + sc.k4w[i]);
      }
      peak_force = std::max(std::max(f1, f2), std::max(f3, f4));
      break;
    }
  }

  return peak_force;
}

inline double step(State& balls, const PhysicsParams& p, double dt,
                   Integrator integrator) {
  StepScratch sc(p.ball_count);
  return step(balls, p, dt, integrator, sc);
}

inline Sample make_sample(double t, const State& balls, const PhysicsParams& p,
                          double max_contact_force) {
  const int n = p.ball_count;
  Sample s;
  s.t = t;
  s.theta.resize(n);
  s.omega.resize(n);
  s.x.resize(n);
  s.z.resize(n);
  for (int i = 0; i < n; ++i) {
    s.theta[i] = balls[i].theta;
    s.omega[i] = balls[i].omega;
    ball_position(balls[i], i, p, s.x[i], s.z[i]);
  }
  s.kinetic = kinetic_energy(balls, p);
  s.potential = potential_energy(balls, p);
  s.contact_potential = contact_potential_energy(balls, p);
  s.total_energy = s.kinetic + s.potential + s.contact_potential;
  s.max_contact_force = max_contact_force;
  return s;
}

inline State initial_state(const PhysicsParams& p, const SimConfig& cfg) {
  State balls(p.ball_count);
  const double angle_rad = cfg.left_angle_deg * kPi / 180.0;
  if (cfg.symmetric && p.ball_count >= 2) {
    balls[0].theta = angle_rad;
    balls[p.ball_count - 1].theta = -angle_rad;
    return balls;
  }
  const int pulled = std::clamp(cfg.pulled_balls, 0, p.ball_count);
  for (int i = 0; i < pulled; ++i) {
    balls[i].theta = angle_rad;
    balls[i].omega = 0.0;
  }
  return balls;
}

inline std::vector<Sample> simulate(const PhysicsParams& p, const SimConfig& cfg) {
  if (p.ball_count < 2) {
    throw std::invalid_argument("ball_count must be >= 2");
  }
  if (cfg.dt <= 0.0 || cfg.t_end < 0.0 || cfg.sample_dt <= 0.0) {
    throw std::invalid_argument("dt, t_end, and sample_dt must be positive");
  }

  State balls = initial_state(p, cfg);
  StepScratch sc(p.ball_count);

  std::vector<Sample> out;
  out.reserve(static_cast<std::size_t>(cfg.t_end / cfg.sample_dt) + 2);

  double t = 0.0;
  double next_sample = cfg.sample_dt;
  double interval_peak_force = 0.0;

  // Evaluate initial contact force at t = 0 (usually 0 with rest gap).
  {
    for (int i = 0; i < p.ball_count; ++i) {
      sc.theta[i] = balls[i].theta;
      sc.omega[i] = balls[i].omega;
    }
    compute_accelerations(sc.theta, sc.omega, p, sc.torque, sc.a0, interval_peak_force);
    out.push_back(make_sample(t, balls, p, interval_peak_force));
    interval_peak_force = 0.0;
  }

  const long long max_steps = static_cast<long long>(std::ceil(cfg.t_end / cfg.dt));
  for (long long step_i = 0; step_i < max_steps; ++step_i) {
    const double h = std::min(cfg.dt, cfg.t_end - t);
    if (h <= 0.0) {
      break;
    }
    const double f = step(balls, p, h, cfg.integrator, sc);
    if (f > interval_peak_force) {
      interval_peak_force = f;
    }
    t += h;

    const bool hit_sample = (t + 0.5 * cfg.dt >= next_sample);
    const bool hit_end = (t + 1.0e-12 >= cfg.t_end);
    if (hit_sample || hit_end) {
      out.push_back(make_sample(t, balls, p, interval_peak_force));
      interval_peak_force = 0.0;
      next_sample += cfg.sample_dt;
    }
    if (hit_end) {
      break;
    }
  }
  return out;
}

}  // namespace cradle
