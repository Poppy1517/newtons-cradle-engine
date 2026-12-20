#include "cradle.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

namespace {

std::string escape_json(const std::string& s) {
  std::string out;
  out.reserve(s.size());
  for (char c : s) {
    if (c == '\\' || c == '"') {
      out.push_back('\\');
    }
    out.push_back(c);
  }
  return out;
}

void print_help(const char* prog) {
  std::cout << "Usage: " << prog << " [options]\n\n"
            << "Five-ball Newton's cradle soft-contact physics engine (C++17).\n\n"
            << "Options:\n"
            << "  --pulled <0..N>        Number of leftmost balls initially lifted (default: 1)\n"
            << "  --symmetric            Lift leftmost (+angle) and rightmost (-angle) balls\n"
            << "  --angle <deg>          Initial release angle in degrees (default: 30.0)\n"
            << "  --e <0.1..1.0>         Coefficient of restitution (default: 0.95)\n"
            << "  --damping <on|off>     Enable/disable hinge damping & air drag (default: on)\n"
            << "  --integrator <name>    explicit | symplectic | verlet | rk4 (default: symplectic)\n"
            << "  --dt <sec>             Physics timestep in seconds (default: 5e-6)\n"
            << "  --duration <sec>       Simulation duration in seconds (default: 4.0)\n"
            << "  --sample-dt <sec>      CSV sampling interval in seconds (default: 0.002)\n"
            << "  --out-dir <dir>        Output directory for CSV/HTML (default: <repo>/outputs)\n"
            << "  --docs-html <path>     Additional HTML output path (e.g. <repo>/docs/index.html)\n"
            << "  --csv-only             Write CSV only, skip HTML generation\n"
            << "  --help                 Show this help message and exit\n";
}

std::filesystem::path resolve_repo_root(const char* argv0) {
  std::error_code ec;
  if (std::filesystem::exists("engine/newton_cradle/cradle.hpp", ec)) {
    return std::filesystem::path(".");
  }
  if (std::filesystem::exists("../../engine/newton_cradle/cradle.hpp", ec)) {
    return std::filesystem::path("../..");
  }
  if (argv0 != nullptr) {
    const auto exe_path = std::filesystem::weakly_canonical(std::filesystem::path(argv0), ec);
    if (!ec) {
      const auto candidate = exe_path.parent_path() / "../..";
      if (std::filesystem::exists(candidate / "engine/newton_cradle/cradle.hpp", ec)) {
        return std::filesystem::weakly_canonical(candidate, ec);
      }
    }
  }
  return std::filesystem::path("../..");
}

struct CliOptions {
  cradle::PhysicsParams params;
  cradle::SimConfig cfg;
  std::string out_dir;
  std::string docs_html;
  bool out_dir_explicit = false;
  bool docs_html_explicit = false;
  bool angle_explicit = false;
  bool csv_only = false;
  bool damping_on = true;
  bool show_help = false;
};

bool require_value(int& i, int argc, char** argv, std::string& val) {
  if (i + 1 >= argc) {
    std::cerr << "Missing value for option " << argv[i] << "\n";
    return false;
  }
  val = argv[++i];
  return true;
}

bool parse_cli(int argc, char** argv, CliOptions& opts) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    std::string val;

    if (arg == "--help" || arg == "-h") {
      opts.show_help = true;
      return true;
    } else if (arg == "--csv-only") {
      opts.csv_only = true;
    } else if (arg == "--symmetric") {
      opts.cfg.symmetric = true;
    } else if (arg == "--pulled") {
      if (!require_value(i, argc, argv, val)) return false;
      opts.cfg.pulled_balls = std::atoi(val.c_str());
      if (opts.cfg.pulled_balls < 0 || opts.cfg.pulled_balls > opts.params.ball_count) {
        std::cerr << "Invalid --pulled value: " << val << " (expected 0.."
                  << opts.params.ball_count << ")\n";
        return false;
      }
    } else if (arg == "--angle") {
      if (!require_value(i, argc, argv, val)) return false;
      opts.cfg.left_angle_deg = std::atof(val.c_str());
      opts.angle_explicit = true;
      if (!std::isfinite(opts.cfg.left_angle_deg) ||
          std::abs(opts.cfg.left_angle_deg) > 85.0) {
        std::cerr << "Invalid --angle value: " << val << " (expected -85..85 deg)\n";
        return false;
      }
    } else if (arg == "--e") {
      if (!require_value(i, argc, argv, val)) return false;
      opts.params.restitution = std::atof(val.c_str());
      if (!std::isfinite(opts.params.restitution) ||
          opts.params.restitution < 0.1 || opts.params.restitution > 1.0) {
        std::cerr << "Invalid --e value: " << val << " (expected 0.1..1.0)\n";
        return false;
      }
    } else if (arg == "--damping") {
      if (!require_value(i, argc, argv, val)) return false;
      if (val == "on" || val == "1" || val == "true") {
        opts.damping_on = true;
      } else if (val == "off" || val == "0" || val == "false") {
        opts.damping_on = false;
      } else {
        std::cerr << "Invalid --damping value: " << val << " (expected on|off)\n";
        return false;
      }
    } else if (arg == "--integrator") {
      if (!require_value(i, argc, argv, val)) return false;
      if (!cradle::parse_integrator(val, opts.cfg.integrator)) {
        std::cerr << "Invalid --integrator value: " << val
                  << " (expected explicit|symplectic|verlet|rk4)\n";
        return false;
      }
    } else if (arg == "--dt") {
      if (!require_value(i, argc, argv, val)) return false;
      opts.cfg.dt = std::atof(val.c_str());
      if (!std::isfinite(opts.cfg.dt) || opts.cfg.dt <= 0.0 || opts.cfg.dt > 0.01) {
        std::cerr << "Invalid --dt value: " << val << " (expected (0, 0.01])\n";
        return false;
      }
    } else if (arg == "--duration") {
      if (!require_value(i, argc, argv, val)) return false;
      opts.cfg.t_end = std::atof(val.c_str());
      if (!std::isfinite(opts.cfg.t_end) || opts.cfg.t_end <= 0.0) {
        std::cerr << "Invalid --duration value: " << val << " (expected > 0)\n";
        return false;
      }
    } else if (arg == "--sample-dt") {
      if (!require_value(i, argc, argv, val)) return false;
      opts.cfg.sample_dt = std::atof(val.c_str());
      if (!std::isfinite(opts.cfg.sample_dt) || opts.cfg.sample_dt <= 0.0) {
        std::cerr << "Invalid --sample-dt value: " << val << " (expected > 0)\n";
        return false;
      }
    } else if (arg == "--out-dir") {
      if (!require_value(i, argc, argv, val)) return false;
      opts.out_dir = val;
      opts.out_dir_explicit = true;
    } else if (arg == "--docs-html") {
      if (!require_value(i, argc, argv, val)) return false;
      opts.docs_html = val;
      opts.docs_html_explicit = true;
    } else if (i == 1 && !arg.empty() && arg[0] != '-') {
      // Backwards compatibility with positional out_dir argument.
      opts.out_dir = arg;
      opts.out_dir_explicit = true;
    } else {
      std::cerr << "Unknown option: " << arg << "\n";
      std::cerr << "Run with --help for usage.\n";
      return false;
    }
  }

  if (!opts.damping_on) {
    opts.params.hinge_damping = 0.0;
    opts.params.air_drag = 0.0;
  }
  return true;
}

bool write_csv(const std::string& path,
               const cradle::PhysicsParams& p,
               const std::vector<cradle::Sample>& samples) {
  std::ofstream f(path);
  if (!f) {
    return false;
  }
  f << "t";
  for (int i = 0; i < p.ball_count; ++i) {
    f << ",theta" << i << ",omega" << i << ",x" << i << ",z" << i;
  }
  f << ",kinetic,potential,contact_potential,total_energy,max_contact_force\n";
  f << std::setprecision(10);
  for (const cradle::Sample& s : samples) {
    f << s.t;
    for (int i = 0; i < p.ball_count; ++i) {
      f << ',' << s.theta[i] << ',' << s.omega[i] << ',' << s.x[i] << ',' << s.z[i];
    }
    f << ',' << s.kinetic << ',' << s.potential << ',' << s.contact_potential
      << ',' << s.total_energy << ',' << s.max_contact_force << '\n';
  }
  return true;
}

std::string build_html(const cradle::PhysicsParams& p,
                       const cradle::SimConfig& cfg,
                       double html_angle_deg,
                       bool damping_on) {
  const std::string initial_ig =
      (cfg.integrator == cradle::Integrator::ExplicitEuler)
          ? "symplectic"
          : cradle::integrator_name(cfg.integrator);

  std::ostringstream config_json;
  config_json << std::setprecision(10);
  config_json << "{"
              << "\"n\":" << p.ball_count
              << ",\"L\":" << p.length
              << ",\"R\":" << p.radius
              << ",\"m\":" << p.mass
              << ",\"g\":" << p.gravity
              << ",\"restGap\":" << p.rest_gap
              << ",\"k\":" << p.contact_stiffness
              << ",\"e\":" << p.restitution
              << ",\"hingeDamping\":" << (damping_on ? p.hinge_damping : 2.0e-4)
              << ",\"airDrag\":" << (damping_on ? p.air_drag : 5.0e-4)
              << ",\"dampingOn\":" << (damping_on ? "true" : "false")
              << ",\"dt\":" << cfg.dt
              << ",\"pulled\":" << std::clamp(cfg.pulled_balls, 1, p.ball_count - 1)
              << ",\"angleDeg\":" << html_angle_deg
              << ",\"integrator\":\"" << initial_ig << "\""
              << "}";

  std::ostringstream html;
  html << R"HTML(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>牛顿摆 · 二维软接触物理沙盒</title>
<style>
  :root {
    --bg: #ffffff;
    --ink: #111111;
    --muted: #666666;
    --line: #dddddd;
    --panel: #fafafa;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    min-height: 100vh;
    background: var(--bg);
    color: var(--ink);
    font-family: "Helvetica Neue", Helvetica, "PingFang SC", -apple-system, sans-serif;
    -webkit-font-smoothing: antialiased;
  }
  main {
    width: min(760px, calc(100% - 32px));
    margin: 0 auto;
    padding: 40px 0 56px;
  }
  header {
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: baseline;
    gap: 8px 16px;
    margin-bottom: 18px;
  }
  h1 {
    margin: 0;
    font-size: 22px;
    font-weight: 500;
    letter-spacing: 0.04em;
  }
  .sub {
    margin: 4px 0 0;
    color: var(--muted);
    font-size: 13px;
    line-height: 1.5;
  }
  .hint {
    color: var(--muted);
    font-size: 12px;
    letter-spacing: 0.02em;
  }
  .stage {
    position: relative;
    border: 1px solid var(--line);
    background: #ffffff;
  }
  canvas {
    display: block;
    width: 100%;
    height: auto;
    background: #ffffff;
  }
  #simCanvas {
    cursor: grab;
    touch-action: none;
  }
  #simCanvas.dragging {
    cursor: grabbing;
  }
  .controls {
    margin-top: 14px;
    display: flex;
    flex-wrap: wrap;
    gap: 8px;
    align-items: center;
  }
  .controls.tuning {
    margin-top: 10px;
    padding: 12px 14px;
    border: 1px solid var(--line);
    background: var(--panel);
    gap: 12px 20px;
    justify-content: space-between;
  }
  button, select, label {
    font: inherit;
    font-size: 12.5px;
    color: var(--ink);
  }
  button {
    border: 1px solid var(--ink);
    border-radius: 0;
    padding: 5px 12px;
    background: #ffffff;
    cursor: pointer;
    line-height: 1.3;
    transition: background 0.12s, color 0.12s;
  }
  button:hover, button.active {
    background: #111111;
    color: #ffffff;
  }
  button.subtle {
    border-color: var(--line);
    color: var(--ink);
  }
  button.subtle:hover, button.subtle.active {
    border-color: #111111;
    background: #111111;
    color: #ffffff;
  }
  .spacer {
    flex: 1 1 auto;
  }
  .ctrl-item {
    display: inline-flex;
    align-items: center;
    gap: 8px;
    white-space: nowrap;
  }
  .ctrl-item .val {
    font-variant-numeric: tabular-nums;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 12px;
    min-width: 38px;
    text-align: right;
  }
  input[type="range"] {
    width: 112px;
    accent-color: #111111;
    cursor: pointer;
  }
  input[type="checkbox"] {
    accent-color: #111111;
    width: 14px;
    height: 14px;
    cursor: pointer;
    margin: 0;
  }
  select {
    border: 1px solid var(--line);
    border-radius: 0;
    background: #ffffff;
    padding: 4px 8px;
    cursor: pointer;
    font-size: 12px;
  }
  select:focus {
    outline: 1px solid #111111;
  }
  .readout {
    margin-top: 16px;
    display: grid;
    grid-template-columns: repeat(4, 1fr);
    gap: 12px;
    border-top: 1px solid var(--line);
    padding-top: 14px;
  }
  .stat .k {
    color: var(--muted);
    font-size: 11px;
    letter-spacing: 0.06em;
  }
  .stat .v {
    margin-top: 3px;
    font-variant-numeric: tabular-nums;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
    font-size: 13.5px;
  }
  .energy-block {
    margin-top: 22px;
    border-top: 1px solid var(--line);
    padding-top: 14px;
  }
  .energy-head {
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: center;
    gap: 8px 16px;
    margin-bottom: 8px;
    font-size: 12px;
  }
  .energy-title {
    color: var(--ink);
    font-weight: 500;
    letter-spacing: 0.03em;
  }
  .legend {
    display: flex;
    flex-wrap: wrap;
    gap: 14px;
    color: var(--muted);
    font-size: 11.5px;
    font-variant-numeric: tabular-nums;
  }
  .legend-item {
    display: inline-flex;
    align-items: center;
    gap: 6px;
  }
  .swatch {
    display: inline-block;
    width: 18px;
    height: 0;
  }
  .swatch.total { border-top: 2px solid #111111; }
  .swatch.ke { border-top: 1.5px dashed #555555; }
  .swatch.pe { border-top: 1.5px dotted #999999; }
  .energy-canvas-wrap {
    border: 1px solid var(--line);
    background: #ffffff;
  }
  .mode-note {
    margin-top: 8px;
    font-size: 11.5px;
    color: var(--muted);
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    gap: 6px;
  }
  footer {
    margin-top: 28px;
    border-top: 1px solid var(--line);
    padding-top: 12px;
    font-size: 11.5px;
    color: var(--muted);
    line-height: 1.6;
  }
  @media (max-width: 600px) {
    main { padding: 24px 0 40px; }
    .readout { grid-template-columns: repeat(2, 1fr); }
    .controls.tuning { justify-content: flex-start; }
    input[type="range"] { width: 96px; }
  }
</style>
</head>
<body>
<main>
  <header>
    <div>
      <h1>牛顿摆</h1>
      <p class="sub" id="subtitle">二维实时仿真 · 单边弹簧-阻尼软接触 · k = 5.0×10⁶ N/m · L = 0.5 m</p>
    </div>
    <div class="hint">点击「开始」释放，或按住任意小球拖动起摆</div>
  </header>

  <div class="stage">
    <canvas id="simCanvas" width="760" height="360"></canvas>
  </div>

  <div class="controls">
    <button type="button" class="subtle preset-btn" data-preset="1">拉 1 球</button>
    <button type="button" class="subtle preset-btn" data-preset="2">拉 2 球</button>
    <button type="button" class="subtle preset-btn" data-preset="3">拉 3 球</button>
    <button type="button" class="subtle preset-btn" data-preset="both">两侧对撞</button>
    <span class="spacer"></span>
    <button id="playBtn" type="button">开始</button>
    <button id="resetBtn" type="button">重置</button>
  </div>

  <div class="controls tuning">
    <label class="ctrl-item">
      <span>恢复系数 e</span>
      <input id="restitution" type="range" min="0.70" max="1.00" step="0.01" value="0.95">
      <span class="val" id="eVal">0.95</span>
    </label>
    <label class="ctrl-item">
      <span>速度</span>
      <input id="speed" type="range" min="0.25" max="2.00" step="0.25" value="1.00">
      <span class="val" id="speedVal">1.00×</span>
    </label>
    <label class="ctrl-item">
      <input id="dampingToggle" type="checkbox" checked>
      <span>阻尼耗散</span>
    </label>
    <label class="ctrl-item">
      <span>积分器</span>
      <select id="integratorSelect">
        <option value="symplectic">Symplectic Euler</option>
        <option value="verlet">Velocity Verlet</option>
        <option value="rk4">RK4</option>
      </select>
    </label>
  </div>

  <div class="readout">
    <div class="stat"><div class="k">时间</div><div class="v" id="outTime">0.000 s</div></div>
    <div class="stat"><div class="k">总能量</div><div class="v" id="outEnergy">—</div></div>
    <div class="stat"><div class="k">左角 / 右角</div><div class="v" id="outAngles">—</div></div>
    <div class="stat"><div class="k">峰值接触力</div><div class="v" id="outForce">0.0 N</div></div>
  </div>

  <section class="energy-block">
    <div class="energy-head">
      <span class="energy-title">实时能量监测（最近 5 s）</span>
      <div class="legend">
        <span class="legend-item"><i class="swatch total"></i>总能量 E: <strong id="legE">—</strong></span>
        <span class="legend-item"><i class="swatch ke"></i>动能 Ek: <strong id="legKe">—</strong></span>
        <span class="legend-item"><i class="swatch pe"></i>势能 Ep: <strong id="legPe">—</strong></span>
      </div>
    </div>
    <div class="energy-canvas-wrap">
      <canvas id="energyCanvas" width="760" height="170"></canvas>
    </div>
    <div class="mode-note">
      <span id="modeDesc">当前模式：真实阻尼（铰链阻尼 + 空气阻力 + 非弹性接触）</span>
      <span id="driftDesc">相对能量变化 ΔE/E₀: 0.00%</span>
    </div>
  </section>

  <footer>
    物理参数与 C++17 核心引擎 <code>cradle.hpp</code> 完全一致：N = 5，L = 0.5 m，R = 0.01 m，m = 0.2 kg，g = 9.81 m/s²，静止间隙 0.1 mm，固定子步长 dt = 5 µs。显示层采用固定横杆与短视觉杆仅改善观察比例，不改变物理求解。
  </footer>
</main>

<script>
(() => {
  const INIT = )HTML";
  html << config_json.str();
  html << R"HTML(;

  // Display-only framing constants. Physics always uses full L = 0.5 m / R = 0.01 m.
  const VIS_ROD = 0.13;
  const VIS_BALL = 1.0;
  const MAX_DRAG_RAD = 75 * Math.PI / 180;
  const ENERGY_WINDOW_SEC = 5.0;
  const ENERGY_SAMPLE_DT = 0.01;
  const MAX_ENERGY_SAMPLES = Math.ceil(ENERGY_WINDOW_SEC / ENERGY_SAMPLE_DT) + 1;

  const N = INIT.n;
  const L = INIT.L;
  const R = INIT.R;
  const M = INIT.m;
  const G = INIT.g;
  const REST_GAP = INIT.restGap;
  const K = INIT.k;
  const DT = INIT.dt;
  const BASE_HINGE_D = INIT.hingeDamping;
  const BASE_AIR_C = INIT.airDrag;
  const INV_I = 1.0 / (M * L * L);
  const G_OVER_L = G / L;
  const MIN_DIST = 2.0 * R;
  const SPACING = 2.0 * R + REST_GAP;

  const pivots = new Float64Array(N);
  for (let i = 0; i < N; i++) {
    pivots[i] = (i - (N - 1) / 2.0) * SPACING;
  }

  // Mutable simulation parameters
  let restitution = INIT.e;
  let dampingOn = INIT.dampingOn;
  let integrator = INIT.integrator;
  let simSpeed = 1.0;
  let playing = false;
  let activePreset = String(INIT.pulled);

  // Derived damping parameters
  let contactC = 0.0;
  let hingeD = BASE_HINGE_D;
  let airC = BASE_AIR_C;
  function updateDampingCoeffs() {
    if (restitution >= 1.0 - 1e-12) {
      contactC = 0.0;
    } else {
      const e = Math.max(restitution, 1e-6);
      const lnE = Math.log(e);
      const mEff = 0.5 * M;
      contactC = -2.0 * lnE * Math.sqrt(K * mEff) / Math.sqrt(Math.PI * Math.PI + lnE * lnE);
    }
    hingeD = dampingOn ? BASE_HINGE_D : 0.0;
    airC = dampingOn ? BASE_AIR_C : 0.0;
  }
  updateDampingCoeffs();

  // Flat typed-array solver buffers (zero allocation inside substep loop)
  const theta = new Float64Array(N);
  const omega = new Float64Array(N);
  const torque = new Float64Array(N);
  const a0 = new Float64Array(N);
  const a1 = new Float64Array(N);
  const tmpT = new Float64Array(N);
  const tmpW = new Float64Array(N);
  const k1t = new Float64Array(N);
  const k1w = new Float64Array(N);
  const k2t = new Float64Array(N);
  const k2w = new Float64Array(N);
  const k3t = new Float64Array(N);
  const k3w = new Float64Array(N);
  const k4t = new Float64Array(N);
  const k4w = new Float64Array(N);

  let simTime = 0.0;
  let simAcc = 0.0;
  let frameMaxForce = 0.0;
  let recentPeakForce = 0.0;
  let lastEnergySampleTime = -1.0;
  let e0Baseline = 0.0;
  const energyHistory = [];

  function computeEnergies() {
    let ke = 0.0;
    let pe = 0.0;
    let ce = 0.0;
    for (let i = 0; i < N; i++) {
      const v = L * omega[i];
      ke += 0.5 * M * v * v;
      pe += M * G * L * (1.0 - Math.cos(theta[i]));
    }
    for (let i = 0; i < N - 1; i++) {
      const ax = pivots[i] - L * Math.sin(theta[i]);
      const az = -L * Math.cos(theta[i]);
      const bx = pivots[i + 1] - L * Math.sin(theta[i + 1]);
      const bz = -L * Math.cos(theta[i + 1]);
      const dx = bx - ax;
      const dz = bz - az;
      const dist = Math.sqrt(dx * dx + dz * dz);
      if (dist < MIN_DIST) {
        const delta = MIN_DIST - dist;
        ce += 0.5 * K * delta * delta;
      }
    }
    return { ke, pe, ce, total: ke + pe + ce };
  }

  function resetEnergyHistory() {
    energyHistory.length = 0;
    const en = computeEnergies();
    e0Baseline = en.total;
    energyHistory.push({ t: simTime, ke: en.ke, pe: en.pe, e: en.total });
    lastEnergySampleTime = simTime;
  }

  function applyPreset(presetKey) {
    activePreset = presetKey;
    for (let i = 0; i < N; i++) {
      theta[i] = 0.0;
      omega[i] = 0.0;
    }
    const rad = INIT.angleDeg * Math.PI / 180.0;
    if (presetKey === 'both') {
      theta[0] = rad;
      theta[N - 1] = -rad;
    } else {
      const count = Math.max(1, Math.min(N - 1, Number(presetKey) || 1));
      for (let i = 0; i < count; i++) {
        theta[i] = rad;
      }
    }
    simTime = 0.0;
    simAcc = 0.0;
    frameMaxForce = 0.0;
    recentPeakForce = 0.0;
    resetEnergyHistory();
    updatePresetButtons();
  }

  function computeAccelerations(th, om, outAlpha) {
    torque.fill(0.0);
    let maxF = 0.0;

    for (let i = 0; i < N - 1; i++) {
      const sa = Math.sin(th[i]);
      const ca = Math.cos(th[i]);
      const sb = Math.sin(th[i + 1]);
      const cb = Math.cos(th[i + 1]);

      const ax = pivots[i] - L * sa;
      const az = -L * ca;
      const bx = pivots[i + 1] - L * sb;
      const bz = -L * cb;

      const dx = bx - ax;
      const dz = bz - az;
      const dist = Math.sqrt(dx * dx + dz * dz);
      if (dist >= MIN_DIST || dist < 1e-15) continue;

      const nx = dx / dist;
      const nz = dz / dist;
      const delta = MIN_DIST - dist;

      const avx = -L * om[i] * ca;
      const avz = L * om[i] * sa;
      const bvx = -L * om[i + 1] * cb;
      const bvz = L * om[i + 1] * sb;

      const vRelN = (bvx - avx) * nx + (bvz - avz) * nz;
      const deltaDot = -vRelN;

      const fMag = K * delta + contactC * deltaDot;
      if (fMag <= 0.0) continue;

      if (fMag > maxF) maxF = fMag;

      const fax = -fMag * nx;
      const faz = -fMag * nz;
      const fbx = fMag * nx;
      const fbz = fMag * nz;

      torque[i] += (-L * ca) * fax - (-L * sa) * faz;
      torque[i + 1] += (-L * cb) * fbx - (-L * sb) * fbz;
    }

    for (let i = 0; i < N; i++) {
      const sa = Math.sin(th[i]);
      const ca = Math.cos(th[i]);
      let tauAir = 0.0;
      if (airC > 0.0) {
        const vx = -L * om[i] * ca;
        const vz = L * om[i] * sa;
        const fx = -airC * vx;
        const fz = -airC * vz;
        tauAir = (-L * ca) * fx - (-L * sa) * fz;
      }
      const tauHinge = -hingeD * om[i];
      outAlpha[i] = -G_OVER_L * sa + (torque[i] + tauAir + tauHinge) * INV_I;
    }

    return maxF;
  }

  function stepPhysics(dt) {
    let f = 0.0;
    if (integrator === 'symplectic') {
      f = computeAccelerations(theta, omega, a0);
      for (let i = 0; i < N; i++) {
        omega[i] += a0[i] * dt;
        theta[i] += omega[i] * dt;
      }
    } else if (integrator === 'verlet') {
      const f0 = computeAccelerations(theta, omega, a0);
      for (let i = 0; i < N; i++) {
        tmpT[i] = theta[i] + omega[i] * dt + 0.5 * a0[i] * dt * dt;
        tmpW[i] = omega[i] + a0[i] * dt;
      }
      const f1 = computeAccelerations(tmpT, tmpW, a1);
      for (let i = 0; i < N; i++) {
        theta[i] = tmpT[i];
        omega[i] += 0.5 * (a0[i] + a1[i]) * dt;
      }
      f = Math.max(f0, f1);
    } else {
      const f1 = computeAccelerations(theta, omega, k1w);
      for (let i = 0; i < N; i++) {
        k1t[i] = omega[i];
        tmpT[i] = theta[i] + 0.5 * dt * k1t[i];
        tmpW[i] = omega[i] + 0.5 * dt * k1w[i];
      }
      const f2 = computeAccelerations(tmpT, tmpW, k2w);
      for (let i = 0; i < N; i++) {
        k2t[i] = tmpW[i];
        tmpT[i] = theta[i] + 0.5 * dt * k2t[i];
        tmpW[i] = omega[i] + 0.5 * dt * k2w[i];
      }
      const f3 = computeAccelerations(tmpT, tmpW, k3w);
      for (let i = 0; i < N; i++) {
        k3t[i] = tmpW[i];
        tmpT[i] = theta[i] + dt * k3t[i];
        tmpW[i] = omega[i] + dt * k3w[i];
      }
      const f4 = computeAccelerations(tmpT, tmpW, k4w);
      for (let i = 0; i < N; i++) {
        k4t[i] = tmpW[i];
        theta[i] += (dt / 6.0) * (k1t[i] + 2 * k2t[i] + 2 * k3t[i] + k4t[i]);
        omega[i] += (dt / 6.0) * (k1w[i] + 2 * k2w[i] + 2 * k3w[i] + k4w[i]);
      }
      f = Math.max(f1, f2, f3, f4);
    }
    simTime += dt;
    if (f > frameMaxForce) frameMaxForce = f;
    if (f > recentPeakForce) recentPeakForce = f;

    if (simTime - lastEnergySampleTime >= ENERGY_SAMPLE_DT) {
      const en = computeEnergies();
      energyHistory.push({ t: simTime, ke: en.ke, pe: en.pe, e: en.total });
      lastEnergySampleTime = simTime;
      const cutoff = simTime - ENERGY_WINDOW_SEC;
      while (energyHistory.length > MAX_ENERGY_SAMPLES || (energyHistory.length > 2 && energyHistory[0].t < cutoff)) {
        energyHistory.shift();
      }
    }
  }

  // DOM bindings
  const simCanvas = document.getElementById('simCanvas');
  const simCtx = simCanvas.getContext('2d');
  const energyCanvas = document.getElementById('energyCanvas');
  const energyCtx = energyCanvas.getContext('2d');
  const playBtn = document.getElementById('playBtn');
  const resetBtn = document.getElementById('resetBtn');
  const eSlider = document.getElementById('restitution');
  const eVal = document.getElementById('eVal');
  const speedSlider = document.getElementById('speed');
  const speedVal = document.getElementById('speedVal');
  const dampingToggle = document.getElementById('dampingToggle');
  const integratorSelect = document.getElementById('integratorSelect');
  const presetButtons = Array.from(document.querySelectorAll('.preset-btn'));

  const outTime = document.getElementById('outTime');
  const outEnergy = document.getElementById('outEnergy');
  const outAngles = document.getElementById('outAngles');
  const outForce = document.getElementById('outForce');
  const legE = document.getElementById('legE');
  const legKe = document.getElementById('legKe');
  const legPe = document.getElementById('legPe');
  const modeDesc = document.getElementById('modeDesc');
  const driftDesc = document.getElementById('driftDesc');

  function setupHiDPI(canvas, logicalW, logicalH) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.round(logicalW * dpr);
    canvas.height = Math.round(logicalH * dpr);
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { w: logicalW, h: logicalH };
  }
  const SIM_SIZE = setupHiDPI(simCanvas, 760, 360);
  const EN_SIZE = setupHiDPI(energyCanvas, 760, 170);

  // Coordinate mapping for main cradle view (rigid visual rods of length VIS_ROD,
  // preserving true swing angle theta and exact ball tangency without clipping).
  const BAR_Z = -L + VIS_ROD;
  const X_PAD = VIS_ROD * Math.sin(MAX_DRAG_RAD) + 2.2 * R;
  const Z_TOP = BAR_Z + 0.018;
  const Z_BOT = BAR_Z - VIS_ROD - R * 2.4;
  const MIN_X = pivots[0] - X_PAD;
  const MAX_X = pivots[N - 1] + X_PAD;
  const PAD = 32;
  const SCALE = Math.min((SIM_SIZE.w - 2 * PAD) / (MAX_X - MIN_X),
                         (SIM_SIZE.h - 2 * PAD) / (Z_TOP - Z_BOT));
  const OX = (SIM_SIZE.w - (MIN_X + MAX_X) * SCALE) / 2;
  const OY = (SIM_SIZE.h + (Z_TOP + Z_BOT) * SCALE) / 2;
  const toX = (x) => OX + x * SCALE;
  const toY = (z) => OY - z * SCALE;
  const fromScreenX = (px) => (px - OX) / SCALE;
  const fromScreenZ = (py) => (OY - py) / SCALE;
  const visX = (i, th) => pivots[i] - VIS_ROD * Math.sin(th);
  const visZ = (th) => BAR_Z - VIS_ROD * Math.cos(th);
  const BALL_R_PX = Math.max(5, R * VIS_BALL * SCALE);

  // Pointer dragging state
  let hoverIdx = -1;
  let dragIdx = -1;

  function getCanvasCoords(ev, canvas, logicalW, logicalH) {
    const rect = canvas.getBoundingClientRect();
    return {
      x: (ev.clientX - rect.left) * (logicalW / rect.width),
      y: (ev.clientY - rect.top) * (logicalH / rect.height),
    };
  }

  function hitTestBall(px, py) {
    let best = -1;
    let bestDist = Math.max(BALL_R_PX * 1.85, 24);
    for (let i = 0; i < N; i++) {
      const bx = visX(i, theta[i]);
      const bz = visZ(theta[i]);
      const d = Math.hypot(px - toX(bx), py - toY(bz));
      if (d < bestDist) {
        bestDist = d;
        best = i;
      }
    }
    return best;
  }

  function applyDragAt(px, py) {
    if (dragIdx < 0) return;
    const worldX = fromScreenX(px);
    const worldZ = fromScreenZ(py);
    const dx = pivots[dragIdx] - worldX;
    const dz = Math.max(0.01, BAR_Z - worldZ);
    const target = Math.max(-MAX_DRAG_RAD, Math.min(MAX_DRAG_RAD, Math.atan2(dx, dz)));

    theta[dragIdx] = target;
    omega[dragIdx] = 0.0;

    // Non-penetrating push along adjacent balls (+theta is toward left / -x)
    for (let i = dragIdx - 1; i >= 0; i--) {
      if (theta[i] < theta[i + 1]) {
        theta[i] = theta[i + 1];
        omega[i] = 0.0;
      }
    }
    for (let i = dragIdx + 1; i < N; i++) {
      if (theta[i] > theta[i - 1]) {
        theta[i] = theta[i - 1];
        omega[i] = 0.0;
      }
    }
    frameMaxForce = 0.0;
    recentPeakForce = 0.0;
  }

  simCanvas.addEventListener('pointerdown', (ev) => {
    const pos = getCanvasCoords(ev, simCanvas, SIM_SIZE.w, SIM_SIZE.h);
    const idx = hitTestBall(pos.x, pos.y);
    if (idx < 0) return;
    dragIdx = idx;
    hoverIdx = idx;
    playing = false;
    simCanvas.classList.add('dragging');
    simCanvas.setPointerCapture(ev.pointerId);
    // Stop residual velocities when user grabs to pose
    omega.fill(0.0);
    applyDragAt(pos.x, pos.y);
  });

  simCanvas.addEventListener('pointermove', (ev) => {
    const pos = getCanvasCoords(ev, simCanvas, SIM_SIZE.w, SIM_SIZE.h);
    if (dragIdx >= 0) {
      applyDragAt(pos.x, pos.y);
    } else {
      hoverIdx = hitTestBall(pos.x, pos.y);
      simCanvas.style.cursor = hoverIdx >= 0 ? 'grab' : 'default';
    }
  });

  function endDrag() {
    if (dragIdx < 0) return;
    dragIdx = -1;
    simCanvas.classList.remove('dragging');
    simCanvas.style.cursor = hoverIdx >= 0 ? 'grab' : 'default';
    omega.fill(0.0);
    simTime = 0.0;
    simAcc = 0.0;
    resetEnergyHistory();
    activePreset = '';
    updatePresetButtons();
    playing = true;
    updatePlayButton();
  }

  simCanvas.addEventListener('pointerup', endDrag);
  simCanvas.addEventListener('pointercancel', endDrag);
  simCanvas.addEventListener('pointerleave', () => {
    if (dragIdx < 0) hoverIdx = -1;
  });

  function updatePlayButton() {
    if (playing) {
      playBtn.textContent = '暂停';
    } else {
      playBtn.textContent = simTime === 0 ? '开始' : '继续';
    }
  }

  function updatePresetButtons() {
    presetButtons.forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.preset === activePreset);
    });
  }

  function updateModeText() {
    if (!dampingOn && restitution >= 1.0 - 1e-12) {
      modeDesc.textContent = '当前模式：理想守恒（e = 1.00，无铰链与空气阻尼）';
    } else if (!dampingOn) {
      modeDesc.textContent = '当前模式：仅接触耗散（无铰链阻尼与空气阻力，e = ' + restitution.toFixed(2) + '）';
    } else if (restitution >= 1.0 - 1e-12) {
      modeDesc.textContent = '当前模式：弹性接触 + 环境阻尼（e = 1.00）';
    } else {
      modeDesc.textContent = '当前模式：真实阻尼（铰链阻尼 + 空气阻力 + 非弹性接触 e = ' + restitution.toFixed(2) + '）';
    }
  }

  // Control wiring
  presetButtons.forEach((btn) => {
    btn.addEventListener('click', () => {
      applyPreset(btn.dataset.preset);
      updatePlayButton();
    });
  });

  playBtn.addEventListener('click', () => {
    playing = !playing;
    updatePlayButton();
  });

  resetBtn.addEventListener('click', () => {
    playing = false;
    applyPreset(activePreset || String(INIT.pulled));
    updatePlayButton();
  });

  eSlider.value = restitution.toFixed(2);
  eVal.textContent = restitution.toFixed(2);
  eSlider.addEventListener('input', () => {
    restitution = Number(eSlider.value);
    eVal.textContent = restitution.toFixed(2);
    updateDampingCoeffs();
    updateModeText();
  });

  speedSlider.addEventListener('input', () => {
    simSpeed = Number(speedSlider.value);
    speedVal.textContent = simSpeed.toFixed(2) + '×';
  });

  dampingToggle.checked = dampingOn;
  dampingToggle.addEventListener('change', () => {
    dampingOn = dampingToggle.checked;
    updateDampingCoeffs();
    updateModeText();
  });

  integratorSelect.value = integrator;
  integratorSelect.addEventListener('change', () => {
    integrator = integratorSelect.value;
  });

  function drawCradle() {
    const W = SIM_SIZE.w;
    const H = SIM_SIZE.h;
    simCtx.clearRect(0, 0, W, H);
    simCtx.fillStyle = '#ffffff';
    simCtx.fillRect(0, 0, W, H);

    // Subtle swing baseline reference line
    const restZ = BAR_Z - VIS_ROD;
    simCtx.strokeStyle = '#efefef';
    simCtx.lineWidth = 1;
    simCtx.beginPath();
    simCtx.moveTo(toX(MIN_X + 0.01), toY(restZ));
    simCtx.lineTo(toX(MAX_X - 0.01), toY(restZ));
    simCtx.stroke();

    // Fixed support bar
    const barHalf = (pivots[N - 1] - pivots[0]) * 0.5 + 0.065;
    simCtx.strokeStyle = '#111111';
    simCtx.lineWidth = 3;
    simCtx.beginPath();
    simCtx.moveTo(toX(-barHalf), toY(BAR_Z));
    simCtx.lineTo(toX(barHalf), toY(BAR_Z));
    simCtx.stroke();

    // Compute display coordinates (rigid visual rod length VIS_ROD at true angle theta)
    const bxArr = [];
    const bzArr = [];
    for (let i = 0; i < N; i++) {
      bxArr.push(visX(i, theta[i]));
      bzArr.push(visZ(theta[i]));
    }

    // Rods & pivot dots
    for (let i = 0; i < N; i++) {
      simCtx.strokeStyle = '#111111';
      simCtx.lineWidth = 1.25;
      simCtx.beginPath();
      simCtx.moveTo(toX(pivots[i]), toY(BAR_Z));
      simCtx.lineTo(toX(bxArr[i]), toY(bzArr[i]));
      simCtx.stroke();

      simCtx.fillStyle = '#111111';
      simCtx.beginPath();
      simCtx.arc(toX(pivots[i]), toY(BAR_Z), 2.1, 0, Math.PI * 2);
      simCtx.fill();
    }

    // Balls (crisp white fill, black stroke, true 1:1 tangent radius)
    for (let i = 0; i < N; i++) {
      const cx = toX(bxArr[i]);
      const cy = toY(bzArr[i]);
      simCtx.fillStyle = '#ffffff';
      simCtx.strokeStyle = '#111111';
      simCtx.lineWidth = (i === dragIdx) ? 2.2 : 1.5;
      simCtx.beginPath();
      simCtx.arc(cx, cy, BALL_R_PX, 0, Math.PI * 2);
      simCtx.fill();
      simCtx.stroke();

      if (i === hoverIdx || i === dragIdx) {
        simCtx.strokeStyle = i === dragIdx ? '#111111' : '#888888';
        simCtx.lineWidth = 1;
        simCtx.setLineDash([3, 3]);
        simCtx.beginPath();
        simCtx.arc(cx, cy, BALL_R_PX + 5, 0, Math.PI * 2);
        simCtx.stroke();
        simCtx.setLineDash([]);
      }
    }

    // Minimal corner scale bar (display indicator)
    if (dragIdx >= 0) {
      const deg = (theta[dragIdx] * 180 / Math.PI).toFixed(1);
      simCtx.fillStyle = '#111111';
      simCtx.font = '12px ui-monospace, SFMono-Regular, Menlo, monospace';
      simCtx.textAlign = 'left';
      simCtx.fillText('Ball ' + dragIdx + ': ' + deg + '°', 14, 24);
    }
  }

  function drawEnergyPlot() {
    const W = EN_SIZE.w;
    const H = EN_SIZE.h;
    const ctx = energyCtx;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(0, 0, W, H);

    const padL = 54;
    const padR = 16;
    const padT = 14;
    const padB = 26;
    const plotW = W - padL - padR;
    const plotH = H - padT - padB;

    let maxE = Math.max(e0Baseline * 1.12, 0.05);
    for (let i = 0; i < energyHistory.length; i++) {
      if (energyHistory[i].e * 1.08 > maxE) maxE = energyHistory[i].e * 1.08;
    }
    const tEnd = Math.max(ENERGY_WINDOW_SEC, simTime);
    const tStart = tEnd - ENERGY_WINDOW_SEC;

    const px = (t) => padL + ((t - tStart) / ENERGY_WINDOW_SEC) * plotW;
    const py = (e) => padT + plotH - (e / maxE) * plotH;

    // Horizontal grid lines & Y ticks
    ctx.font = '10.5px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    const ticks = 4;
    for (let i = 0; i <= ticks; i++) {
      const val = (maxE * i) / ticks;
      const y = py(val);
      ctx.strokeStyle = i === 0 ? '#cccccc' : '#efefef';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + plotW, y);
      ctx.stroke();

      ctx.fillStyle = '#666666';
      ctx.fillText(val.toFixed(3), padL - 7, y);
    }

    // X ticks
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (let i = 0; i <= 5; i++) {
      const tv = tStart + (ENERGY_WINDOW_SEC * i) / 5;
      const x = px(tv);
      ctx.strokeStyle = '#efefef';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + plotH);
      ctx.stroke();

      ctx.fillStyle = '#666666';
      ctx.fillText(tv.toFixed(1) + 's', x, padT + plotH + 6);
    }

    // Baseline E0 reference
    if (e0Baseline > 1e-6) {
      const y0 = py(e0Baseline);
      ctx.strokeStyle = '#d4d4d4';
      ctx.lineWidth = 1;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(padL, y0);
      ctx.lineTo(padL + plotW, y0);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    function drawSeries(key, color, width, dash) {
      if (energyHistory.length === 0) return;
      if (energyHistory.length === 1) {
        const pt = energyHistory[0];
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(px(pt.t), py(Math.max(0, pt[key])), 2.4, 0, Math.PI * 2);
        ctx.fill();
        return;
      }
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.setLineDash(dash);
      ctx.beginPath();
      for (let i = 0; i < energyHistory.length; i++) {
        const pt = energyHistory[i];
        const x = px(pt.t);
        const y = py(Math.max(0, pt[key]));
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.setLineDash([]);
    }

    drawSeries('pe', '#999999', 1.4, [2, 3]);
    drawSeries('ke', '#555555', 1.3, [6, 4]);
    drawSeries('e', '#111111', 1.8, []);

    // Outer frame line on left/bottom
    ctx.strokeStyle = '#bbbbbb';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(padL, padT);
    ctx.lineTo(padL, padT + plotH);
    ctx.lineTo(padL + plotW, padT + plotH);
    ctx.stroke();

    // Axis unit label
    ctx.fillStyle = '#666666';
    ctx.font = '10px "Helvetica Neue", Helvetica, sans-serif';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    ctx.fillText('J', 8, padT);
  }

  function updateReadouts() {
    const en = computeEnergies();
    const a0Deg = (theta[0] * 180 / Math.PI).toFixed(1);
    const aLastDeg = (theta[N - 1] * 180 / Math.PI).toFixed(1);
    outTime.textContent = simTime.toFixed(3) + ' s';
    outEnergy.textContent = en.total.toFixed(5) + ' J';
    outAngles.textContent = a0Deg + '° / ' + aLastDeg + '°';
    outForce.textContent = recentPeakForce.toFixed(1) + ' N';

    legE.textContent = en.total.toFixed(4) + ' J';
    legKe.textContent = en.ke.toFixed(4) + ' J';
    legPe.textContent = en.pe.toFixed(4) + ' J';

    if (e0Baseline > 1e-8) {
      const driftPct = ((en.total - e0Baseline) / e0Baseline) * 100;
      const sign = driftPct >= 0 ? '+' : '';
      driftDesc.textContent = '相对能量变化 ΔE/E₀: ' + sign + driftPct.toFixed(3) + '%';
    } else {
      driftDesc.textContent = '相对能量变化 ΔE/E₀: 0.000%';
    }
  }

  let lastFrame = performance.now();
  function tick(now) {
    const wallDt = Math.min(0.04, Math.max(0.0, (now - lastFrame) / 1000.0));
    lastFrame = now;

    if (playing && dragIdx < 0) {
      frameMaxForce = 0.0;
      recentPeakForce *= Math.exp(-wallDt / 0.25);
      simAcc += wallDt * simSpeed;
      const steps = Math.min(Math.floor(simAcc / DT), 20000);
      simAcc -= steps * DT;
      for (let s = 0; s < steps; s++) {
        stepPhysics(DT);
      }
      if (frameMaxForce > recentPeakForce) {
        recentPeakForce = frameMaxForce;
      }
    }

    drawCradle();
    drawEnergyPlot();
    updateReadouts();
    requestAnimationFrame(tick);
  }

  applyPreset(activePreset);
  updateModeText();
  updatePlayButton();
  requestAnimationFrame(tick);
})();
</script>
</body>
</html>
)HTML";
  return html.str();
}

bool write_text_file(const std::string& path, const std::string& content) {
  const std::filesystem::path p(path);
  if (p.has_parent_path()) {
    std::error_code ec;
    std::filesystem::create_directories(p.parent_path(), ec);
  }
  std::ofstream out(path);
  if (!out) {
    return false;
  }
  out << content;
  return static_cast<bool>(out);
}

void print_summary(const cradle::PhysicsParams& p,
                   const cradle::SimConfig& cfg,
                   const std::vector<cradle::Sample>& samples) {
  if (samples.empty()) {
    return;
  }
  const int n = p.ball_count;
  const cradle::Sample& s0 = samples.front();
  double e_max = s0.total_energy;
  double e_min = s0.total_energy;
  double max_force = 0.0;
  double max_mid = 0.0;
  double max_right = 0.0;
  std::size_t first_transfer = 0;

  for (std::size_t i = 0; i < samples.size(); ++i) {
    const cradle::Sample& s = samples[i];
    e_max = std::max(e_max, s.total_energy);
    e_min = std::min(e_min, s.total_energy);
    max_force = std::max(max_force, s.max_contact_force);
    for (int b = 1; b < n - 1; ++b) {
      max_mid = std::max(max_mid, std::abs(s.theta[b]));
    }
    max_right = std::max(max_right, std::abs(s.theta[n - 1]));
    if (first_transfer == 0 && std::abs(s.theta[n - 1]) > 5.0 * cradle::kPi / 180.0) {
      first_transfer = i;
    }
  }

  std::cout << std::setprecision(6);
  std::cout << "integrator=" << cradle::integrator_name(cfg.integrator)
            << "  dt=" << cfg.dt
            << "  pulled=" << cfg.pulled_balls
            << "  angle_deg=" << cfg.left_angle_deg << "\n";
  std::cout << "model=soft-contact"
            << "  e=" << p.restitution
            << "  k=" << p.contact_stiffness
            << "  c=" << p.contact_damping()
            << "  gap=" << p.rest_gap
            << "  hinge_d=" << p.hinge_damping
            << "  air_c=" << p.air_drag << "\n";
  std::cout << "balls=" << n
            << "  L=" << p.length
            << "  R=" << p.radius
            << "  m=" << p.mass
            << "  spacing=" << p.pivot_spacing() << "\n";
  std::cout << "samples=" << samples.size()
            << "  t0=" << s0.t
            << "  t_end=" << samples.back().t << "\n";
  std::cout << "E0=" << s0.total_energy
            << " J  E_end=" << samples.back().total_energy
            << " J  E_range=[" << e_min << ", " << e_max << "]"
            << "  peak_force=" << max_force << " N\n";
  std::cout << "max|theta_mid|=" << (max_mid * 180.0 / cradle::kPi) << " deg"
            << "  max|theta_right|=" << (max_right * 180.0 / cradle::kPi) << " deg\n";
  if (first_transfer > 0) {
    const cradle::Sample& hit = samples[first_transfer];
    std::cout << "first large right swing at t=" << hit.t
              << " s  theta_right=" << (hit.theta[n - 1] * 180.0 / cradle::kPi) << " deg"
              << "  theta_left=" << (hit.theta[0] * 180.0 / cradle::kPi) << " deg\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  const std::filesystem::path repo_root = resolve_repo_root(argc > 0 ? argv[0] : nullptr);
  CliOptions opts;
  opts.out_dir = (repo_root / "outputs").string();
  if (!parse_cli(argc, argv, opts)) {
    return 2;
  }
  if (opts.show_help) {
    print_help(argv[0]);
    return 0;
  }

  std::cout << "Simulating " << opts.params.ball_count
            << "-ball Newton's cradle (" << cradle::integrator_label(opts.cfg.integrator)
            << ", e=" << opts.params.restitution << ")...\n";

  const std::vector<cradle::Sample> samples = cradle::simulate(opts.params, opts.cfg);
  print_summary(opts.params, opts.cfg, samples);

  {
    std::error_code ec;
    std::filesystem::create_directories(opts.out_dir, ec);
  }

  const std::string csv_path = opts.out_dir + "/newton_cradle_engine.csv";
  if (!write_csv(csv_path, opts.params, samples)) {
    std::cerr << "Failed to write " << csv_path << "\n";
    return 1;
  }
  std::cout << "wrote " << escape_json(csv_path) << "\n";

  if (!opts.csv_only) {
    const double html_angle_deg = opts.angle_explicit ? opts.cfg.left_angle_deg : 60.0;
    const std::string html = build_html(opts.params, opts.cfg, html_angle_deg, opts.damping_on);
    const std::string html_path = opts.out_dir + "/newton_cradle_engine.html";
    if (!write_text_file(html_path, html)) {
      std::cerr << "Failed to write " << html_path << "\n";
      return 1;
    }
    std::cout << "wrote " << escape_json(html_path) << "\n";

    std::string docs_path = opts.docs_html;
    if (!opts.docs_html_explicit && !opts.out_dir_explicit) {
      std::error_code ec;
      const auto default_docs_dir = repo_root / "docs";
      if (std::filesystem::exists(default_docs_dir, ec)) {
        docs_path = (default_docs_dir / "index.html").string();
      }
    }
    if (!docs_path.empty()) {
      if (!write_text_file(docs_path, html)) {
        std::cerr << "Failed to write " << docs_path << "\n";
        return 1;
      }
      std::cout << "wrote " << escape_json(docs_path) << "\n";
    }
    std::cout << "Open animation: http://127.0.0.1:8765/outputs/newton_cradle_engine.html\n";
  }

  return 0;
}
