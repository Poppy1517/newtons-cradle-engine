# Newton's Cradle — C++17 物理仿真引擎

[![CI](https://github.com/Poppy1517/newtons-cradle-engine/actions/workflows/ci.yml/badge.svg)](https://github.com/Poppy1517/newtons-cradle-engine/actions/workflows/ci.yml)
![C++17](https://img.shields.io/badge/C%2B%2B-17-111111?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-111111?style=flat-square)

基于 C++17 编写的五球牛顿摆二维软接触仿真引擎，附带单文件 HTML5 Canvas 交互页面，以及与 MuJoCo 3.17 的轨迹和能量对比。

![五球牛顿摆四场景预览](assets/cradle_preview.svg)

> 交互页面源文件位于 [`docs/index.html`](docs/index.html)。当前仓库为私有状态，尚未开启 GitHub Pages，因此在线链接暂不可访问；将仓库改为公开并启用 Pages（`main` 分支 `/docs` 目录）后即可直接访问。

---

## 主要功能

- **二维交互页面**：内置与 C++ 一致的软接触求解逻辑（`dt = 5 µs`）。默认停在 `60°`，点击「开始」释放或直接拖动小球起摆；支持切换预设、恢复系数 `e`（`0.70–1.00`）、阻尼开关和积分器，下方实时绘制能量曲线。
- **参数化 C++ 核心**：物理参数集中放在 `PhysicsParams` 与 `SimConfig` 中，可通过命令行直接传参运行不同初值与积分器，无需重新编译。
- **四种数值积分器**：实现 `Explicit Euler`、`Symplectic Euler`（默认）、`Velocity Verlet` 和 `RK4`，用于对比能量漂移。
- **单元测试与 CI**：包含 4 项基础物理检查（`make test`），通过 GitHub Actions 在 Linux 和 macOS 上自动编译测试。

---

## 物理模型

每个小球 `i` 建模为绕 `+y` 轴旋转的刚性单摆：

$$
x_i = x_{p,i} - L \sin\theta_i, \qquad z_i = -L \cos\theta_i
$$

$$
I \ddot{\theta}_i = -m g L \sin\theta_i + \tau_{\text{contact},i} + \tau_{\text{air},i} - d_h \dot{\theta}_i, \qquad I = m L^2
$$

相邻挂点间距为 `2R + g₀`（静止间隙 `g₀ = 0.1 mm`）。当球心距 `d < 2R`（压缩量 `δ = 2R - d > 0`）时，法向接触力与阻尼系数为：

$$
F_n = \max\!\left(0,\; k\delta + c\dot{\delta}\right)
$$

$$
c = \frac{-2 \ln(e)\sqrt{k \, m_{\text{eff}}}}{\sqrt{\pi^2 + (\ln e)^2}}, \qquad m_{\text{eff}} = \frac{m}{2}
$$

当 `e = 1.0` 时，`c = 0`。系统总能量包含动能、重力势能和接触弹性势能：

$$
E = \sum_{i=0}^{N-1} \left[\frac{1}{2} m (L\dot{\theta}_i)^2 + m g L (1 - \cos\theta_i)\right] + \sum_{\delta_j > 0} \frac{1}{2} k \delta_j^2
$$

| 参数 | 符号 | 默认值 | 单位 |
|---|---|---|---|
| 球数 | `N` | `5` | — |
| 摆长 | `L` | `0.5` | m |
| 球半径 | `R` | `0.01` | m |
| 球质量 | `m` | `0.2` | kg |
| 重力加速度 | `g` | `9.81` | m/s² |
| 静止间隙 | `g₀` | `1.0e-4` | m |
| 接触刚度 | `k` | `5.0e6` | N/m |
| 恢复系数 | `e` | `0.95` | — |
| 铰链阻尼 | `d_h` | `2.0e-4` | N·m·s/rad |
| 空气阻力 | `c_air` | `5.0e-4` | N·s/m |
| 时间步长 | `Δt` | `5.0e-6` | s |

---

## 实验验证

### 1. 四种积分器能量漂移对比

测试条件：`e = 1.0`、无阻尼、`Δt = 5 µs`、初角 `θ₀ = 30°`、时长 `4.0 s`（800,000 步），初始总能量 `E₀ = 0.131429 J`。

![四种积分器能量漂移对比](assets/integrator_energy_drift.svg)

| 积分器 | 终态能量 (J) | 最大相对漂移 | 终态相对误差 |
|---|---|---|---|
| `Explicit Euler` | `0.411904` | `213.4040%` | `+2.134e+00` |
| `Symplectic Euler` | `0.131436` | `0.5844%` | `+5.110e-05` |
| `Velocity Verlet` | `0.131467` | `0.0317%` | `+2.915e-04` |
| `RK4` | `0.131426` | `0.0080%` | `-2.197e-05` |

- **结论**：显式欧拉不适合刚性接触仿真（会持续注入虚假能量并发散）；半隐式辛欧拉长期稳定但碰撞瞬间存在有界波动；在相同步长下，`RK4` 精度最高（代价是每步计算 4 次受力），`Velocity Verlet` 在精度与计算量之间更均衡。

### 2. C++ 引擎 vs MuJoCo 3.17

测试条件：左 1 球 `θ₀ = 30°` 释放，`E₀ = 0.131429 J`，时长 `4.0 s`。MuJoCo 模型见 [`models/newton_cradle_5.xml`](models/newton_cradle_5.xml)（`Δt = 30 µs`，`solref="0.00006 0.5"`，`damping="0"`）。

![C++ 引擎与 MuJoCo 对比](assets/cpp_vs_mujoco.svg)

| 指标 | C++ 引擎 | MuJoCo 3.17 | 差值 |
|---|---|---|---|
| 首次传递时刻（右球摆角超过 5°） | `0.406 s` | `0.402 s` | `+0.004 s` |
| 末球最大摆角 | `27.24°` | `29.29°` | `-2.05°` |
| 前期中间球最大摆角（`t ≤ 1.2 s`） | `1.79°` | `1.40°` | `+0.39°` |
| 全程中间球最大摆角 | `4.36°` | `4.99°` | `-0.63°` |
| 结束能量（保留率） | `0.050311 J` (`38.3%`) | `0.027605 J` (`21.0%`) | — |

**结论与局限**：首次碰撞两者时间相差 `4 ms`、摆角与泄漏量级一致，验证了自研 C++ 引擎的基础动力学和动量传递正确。多次回弹后差异主要来自接触建模方式不同：约 `t ≈ 1.08 s` 回撞时，MuJoCo 四处相切接触同时激活，单次求解耗散约 `54%` 能量；C++ 因保留 `0.1 mm` 静止间隙按两两顺序接触，衰减相对平缓。代码未对后续碰撞做非物理修正。

---

## 快速开始

```bash
# 编译并运行单元测试
make test

# 运行默认仿真，生成 outputs/ 与 docs/index.html
make run
```

命令行示例：

```bash
# 拉起 2 球、初角 60°、恢复系数 0.98、使用 RK4
./engine/newton_cradle/newton_cradle --pulled 2 --angle 60 --e 0.98 --integrator rk4

# 两侧各拉起 1 球对称对撞
./engine/newton_cradle/newton_cradle --symmetric --angle 60

# 查看全部参数
./engine/newton_cradle/newton_cradle --help
```

复现预览图与对比图（需要 Python + MuJoCo）：

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
./.venv/bin/python scripts/generate_benchmarks.py
```

---

## 目录结构

```text
.
├── .github/workflows/ci.yml        # GitHub Actions CI
├── Makefile                        # 构建、运行与测试入口
├── LICENSE                         # MIT 协议
├── README.md
├── requirements.txt                # MuJoCo 与 NumPy 依赖
├── engine/newton_cradle/
│   ├── cradle.hpp                  # 物理模型与四种积分器
│   ├── main.cpp                    # 命令行入口与 HTML 页面生成
│   ├── tests.cpp                   # 单元测试
│   └── Makefile
├── models/
│   ├── newton_cradle_2.xml         # 两球 MuJoCo 模型
│   └── newton_cradle_5.xml         # 五球 MuJoCo 对标模型
├── scripts/
│   └── generate_benchmarks.py      # 生成预览动图与对比图
├── assets/
│   ├── cradle_preview.svg          # 四宫格动态预览
│   ├── integrator_energy_drift.svg # 积分器能量漂移图
│   └── cpp_vs_mujoco.svg           # C++ 与 MuJoCo 对比图
└── docs/
    ├── .nojekyll
    └── index.html                  # 交互页面
```
