# Newton's Cradle — C++17 Soft-Contact Physics Engine

[![CI](https://github.com/Poppy1517/newtons-cradle-engine/actions/workflows/ci.yml/badge.svg)](https://github.com/Poppy1517/newtons-cradle-engine/actions/workflows/ci.yml)
[![Live Demo](https://img.shields.io/badge/Live%20Demo-Interactive%20Sandbox-111111?style=flat-square)](https://poppy1517.github.io/newtons-cradle-engine/)
![C++17](https://img.shields.io/badge/C%2B%2B-17-111111?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-111111?style=flat-square)

**五球牛顿摆二维软接触物理引擎（C++17 零依赖核心 + HTML5 Canvas 在线交互沙盒 + MuJoCo 3.17 对标验证）**

A standalone, zero-dependency **C++17** rigid-pendulum and soft-contact physics engine for a five-ball Newton's cradle, paired with a single-file **HTML5 Canvas interactive physics sandbox**, four switchable numerical integrators, automated physics unit tests, and quantitative cross-validation against **MuJoCo 3.17**.

![Newton's Cradle Live Vector Preview](assets/cradle_preview.svg)

> **👉 在线交互演示 (Live Interactive Sandbox)**: **[https://poppy1517.github.io/newtons-cradle-engine/](https://poppy1517.github.io/newtons-cradle-engine/)**
> - 零外部依赖单文件交互沙盒（源码位于 [`docs/index.html`](docs/index.html)）：默认拉起 `60°`，点击 **「开始」** 释放，或直接用鼠标/触屏按住任意小球拖拽起摆，支持实时调节恢复系数、阻尼与数值积分器并观测能量守恒/衰减曲线。

---

## 核心亮点 (Key Highlights)

- **可交互二维物理沙盒（零外部依赖）**：网页端同构实现与 `cradle.hpp` 完全一致的软接触动力学与 `dt = 5 µs` 子步长求解器；支持鼠标/触屏直接拖拽小球起摆、一键预设（`拉 1 球` / `拉 2 球` / `拉 3 球` / `两侧对撞`）、实时调节恢复系数 `e ∈ [0.70, 1.00]`、阻尼开关与积分器，并在下方同步绘制**总能量 / 动能 / 势能**实时曲线。
- **参数化 C++17 核心与 CLI 实验支持**：物理参数封装于 `PhysicsParams` 与 `SimConfig`，无需修改源码重编译即可通过命令行完成球数、初角、恢复系数、阻尼与积分器扫描实验。
- **四种数值积分器能量守恒对比**：内置 `Explicit Euler`、`Symplectic Euler`（默认）、`Velocity Verlet`、`RK4`，在无耗散极限（80 万步，$\Delta t = 5\ \mu\text{s}$）下定量对比能量漂移。
- **对标工业级仿真器 MuJoCo 3.17**：通过同几何、同初值 MJCF 模型进行交叉验证，完整记录首次动量传递延迟、摆角轨迹、中间球色散与能量衰减。
- **自动化物理单元测试与跨平台 CI**：纯 C++17 编写 4 项物理铁律测试（`make test`），GitHub Actions 在 `ubuntu-latest` 与 `macos-latest` 双平台自动构建与校验。

---

## 物理建模 (Physical Model)

每个小球 $i \in \{0, \dots, N-1\}$ 建模为绕 $+y$ 轴旋转的刚性单摆（摆长 $L = 0.5\text{ m}$，质量 $m = 0.2\text{ kg}$，球半径 $R = 0.01\text{ m}$）：

$$x_i = x_{p,i} - L \sin\theta_i, \qquad z_i = -L \cos\theta_i$$

$$I \ddot{\theta}_i = -m g L \sin\theta_i + \tau_{\text{contact}, i} + \tau_{\text{air}, i} - d_h \dot{\theta}_i, \qquad I = m L^2$$

### 单边线性弹簧-阻尼软接触 (Unilateral Soft Contact)

相邻挂点间距设为 $2R + g_0$（静止间隙 $g_0 = 0.1\text{ mm}$，消除初始预紧力）。当相邻球心距 $d < 2R$（压缩量 $\delta = 2R - d > 0$）时，单边法向接触力为：

$$F_n = \max\!\left(0,\; k\delta + c\dot{\delta}\right)$$

接触阻尼系数 $c$ 由目标恢复系数 $e$ 在等质量二体碰撞（等效质量 $m_{\text{eff}} = m/2$）下解析求得：

$$c = \frac{-2 \ln(e)\sqrt{k \, m_{\text{eff}}}}{\sqrt{\pi^2 + (\ln e)^2}}$$

当 $e = 1.0$ 时 $\ln(e) = 0 \implies c = 0$，退化为纯弹性无耗散接触且无粘连拉力。系统总机械能完整计入动能、重力势能与接触弹性势能：

$$E = \sum_{i=0}^{N-1} \left[\frac{1}{2} m (L\dot{\theta}_i)^2 + m g L (1 - \cos\theta_i)\right] + \sum_{\delta_j > 0} \frac{1}{2} k \delta_j^2$$

### 默认物理参数 (Default Parameters)

| 参数 (Parameter) | 符号 | 默认值 | 单位 |
|---|---|---|---|
| 小球数量 (Ball count) | $N$ | `5` | — |
| 摆长 (Rod length) | $L$ | `0.5` | m |
| 球半径 (Ball radius) | $R$ | `0.01` | m |
| 球质量 (Ball mass) | $m$ | `0.2` | kg |
| 重力加速度 (Gravity) | $g$ | `9.81` | m/s² |
| 静止间隙 (Rest gap) | $g_0$ | `1.0e-4` | m |
| 接触刚度 (Contact stiffness) | $k$ | `5.0e6` | N/m |
| 恢复系数 (Restitution) | $e$ | `0.95` | — |
| 铰链粘滞阻尼 (Hinge damping) | $d_h$ | `2.0e-4` | N·m·s/rad |
| 空气阻力系数 (Air drag) | $c_{\text{air}}$ | `5.0e-4` | N·s/m |
| 积分时间步长 (Timestep) | $\Delta t$ | `5.0e-6` | s |

---

## 验证与基准实验 (Verification & Benchmarks)

### 1. 四种数值积分器的能量守恒对比

在理想保守极限（$e = 1.0$，铰链阻尼与空气阻力均关闭，$\Delta t = 5\ \mu\text{s}$，时长 $4.0\text{ s}$ 共 800,000 步，初角 $\theta_0 = 30^\circ$，初始总能量 $E_0 = 0.131429\text{ J}$）下：

![Numerical Integrator Energy Drift](assets/integrator_energy_drift.svg)

| 积分器 (Integrator) | $E_{\text{end}}$ (J) | 最大相对漂移 $\max \lvert\Delta E\rvert / E_0$ | 终态相对误差 $\Delta E_{\text{end}} / E_0$ |
|---|---|---|---|
| `Explicit Euler` | `0.411904` | `213.4040%` | `+2.134e+00` |
| `Symplectic Euler` | `0.131436` | `0.5844%` | `+5.110e-05` |
| `Velocity Verlet` | `0.131467` | `0.0317%` | `+2.915e-04` |
| `RK4` | `0.131426` | `0.0080%` | `-2.197e-05` |

- **`Explicit Euler`（显式前向欧拉）**：在每次高刚度碰撞中不断注入虚假能量，4 秒内总能量发散至初始值的 `3.1 倍`以上。
- **`Symplectic Euler`（半隐式辛欧拉）**：碰撞挤压瞬间存在有界的 $O(\omega_n \Delta t)$ 振荡（$\omega_n \Delta t \approx 0.035$），脱离接触后迅速回到 `+0.005%` 附近，长期无发散。
- **`Velocity Verlet` 与 `RK4`**：全程最大相对误差分别控制在 `0.032%` 与 `0.008%` 以内（Verlet 的微小残余阶跃来自单边接触在 $\delta = 0$ 处的 $C^0$ 导数折点）。

### 2. 自研 C++17 引擎 vs MuJoCo 3.17 对标验证

相同几何与初值（左 1 球 $\theta_0 = 30^\circ$ 静止释放，$E_0 = 0.131429\text{ J}$，时长 $4.0\text{ s}$），对比自研弹簧-阻尼求解器与 [`models/newton_cradle_5.xml`](models/newton_cradle_5.xml)（`implicitfast`，$\Delta t = 30\ \mu\text{s}$，`solref="0.00006 0.5"`，`damping="0"`）：

![C++ Engine vs MuJoCo Comparison](assets/cpp_vs_mujoco.svg)

| 对比指标 (Metric) | 自研 C++17 引擎 | MuJoCo 3.17 | 差值 |
|---|---|---|---|
| 初始总能量 $E_0$ | `0.131429 J` | `0.131429 J` | `0.000 J` |
| 首次动量传递时刻 ($\lvert\theta_4\rvert > 5^\circ$) | `0.406 s` | `0.402 s` | `+0.004 s` |
| 末球最大摆角 $\max\lvert\theta_4\rvert$ | `27.24°` | `29.29°` | `-2.05°` |
| 前期中间球最大微振 ($t \le 1.2\text{ s}$) | `1.79°` | `1.40°` | `+0.39°` |
| 4 秒全程中间球最大摆角 | `4.36°` | `4.99°` | `-0.63°` |
| 4 秒末剩余能量 $E_{\text{end}}$（保留率） | `0.050311 J` (`38.3%`) | `0.027605 J` (`21.0%`) | — |

### 3. 物理模型局限性说明 (Model Limitations)

真实钢球依靠微秒级非线性赫兹（Hertzian，$F \propto \delta^{3/2}$）应力波传递动量。在上述两种软接触简化模型中：
- **首次碰撞**：两者动量传递时刻仅相差 `4 ms`（源于 C++ 设定的 `0.1 mm` 静止间隙 vs MuJoCo 相切初态），中间三球泄漏摆角均小于 `2°`。
- **多次回弹色散**：随碰撞次数增加，能量逐渐向中间球色散。尤其在约 `t ≈ 1.08 s` 回撞时，MuJoCo 因四处相切接触同时激活约束阻抗求解（`dampratio=0.5`），单次集体冲量耗散了约 `54%` 能量；而 C++ 凭借微小间隙保持了逐对脉冲传播，衰减呈均匀阶梯状。本引擎未对后续碰撞做任何非物理修正，完整保留真实数值行为。

---

## 快速开始 (Quick Start)

### 1. 编译、测试与生成可视化页面

```bash
# 运行全部 C++17 物理单元测试（兼容 clang++ / g++）
make test

# 编译并运行默认仿真，同时生成：
#   - outputs/newton_cradle_engine.csv
#   - outputs/newton_cradle_engine.html
#   - docs/index.html（用于 GitHub Pages 在线沙盒）
make run
```

直接用浏览器打开 `docs/index.html` 或 `outputs/newton_cradle_engine.html` 即可交互体验。

### 2. 命令行参数实验 (CLI Usage)

```bash
# 拉起左侧 2 球、初角 45°、恢复系数 0.98、使用 RK4 积分器
./engine/newton_cradle/newton_cradle --pulled 2 --angle 45 --e 0.98 --integrator rk4

# 无阻尼理想能量守恒实验（仅导出 CSV）
./engine/newton_cradle/newton_cradle --e 1.0 --damping off --integrator verlet --duration 4.0 --csv-only

# 查看完整参数说明
./engine/newton_cradle/newton_cradle --help
```

### 3. 复现对比图表（可选，需 Python + MuJoCo）

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
./.venv/bin/python scripts/generate_benchmarks.py
```

---

## 目录结构 (Repository Structure)

```text
.
├── .github/workflows/ci.yml        # GitHub Actions 跨平台自动测试 (Ubuntu + macOS)
├── Makefile                        # 顶层一键构建入口 (all / run / test / clean)
├── LICENSE                         # MIT 开源协议
├── README.md
├── requirements.txt                # MuJoCo + NumPy（用于复现基准对比图）
├── engine/newton_cradle/
│   ├── cradle.hpp                  # 参数化物理核心与 4 种数值积分器
│   ├── main.cpp                    # 命令行入口、CSV 导出与交互式 HTML 沙盒生成器
│   ├── tests.cpp                   # 零依赖 C++17 物理单元测试
│   └── Makefile
├── models/
│   ├── newton_cradle_2.xml         # 两球 MuJoCo MJCF 参考模型
│   └── newton_cradle_5.xml         # 五球 MuJoCo MJCF 对标模型
├── scripts/
│   └── generate_benchmarks.py      # 自动生成动态预览图与两组基准对比 SVG
├── assets/
│   ├── cradle_preview.svg          # README 顶部五球牛顿摆矢量动画预览
│   ├── integrator_energy_drift.svg # 实验 A：4 种积分器能量漂移对比图
│   └── cpp_vs_mujoco.svg           # 实验 B：自研 C++17 引擎 vs MuJoCo 3.17 对比图
└── docs/
    ├── .nojekyll                   # GitHub Pages 静态直出标记
    └── index.html                  # GitHub Pages 在线交互式物理沙盒
```
