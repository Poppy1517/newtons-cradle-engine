# Newton's Cradle — 多体接触动力学仿真

![C++17](https://img.shields.io/badge/C%2B%2B-17-111111?style=flat-square)
[![Python](https://img.shields.io/badge/Python-3-111111?style=flat-square)](scripts/generate_benchmarks.py)
[![MuJoCo](https://img.shields.io/badge/MuJoCo-3.17-111111?style=flat-square)](models/newton_cradle_5.xml)
[![CI](https://github.com/Poppy1517/newtons-cradle-engine/actions/workflows/ci.yml/badge.svg)](https://github.com/Poppy1517/newtons-cradle-engine/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-MIT-111111?style=flat-square)](LICENSE)

用 C++17 模拟五球牛顿摆，研究碰撞中的动量传递与能量耗散。

- **接触建模**　用单边弹簧–阻尼模型计算球间接触力。
- **数值求解**　在相同步长下比较四种积分器的能量漂移。
- **对照实验**　与 MuJoCo 对比摆角和能量变化。

**[在线交互演示](https://poppy1517.github.io/newtons-cradle-engine/)** · [数值实验](#数值实验) · [物理模型](#物理模型) · [快速开始](#快速开始)

![五球牛顿摆的四种起摆方式](assets/cradle_preview.svg)

拖动小球，调节恢复系数和阻尼，观察实时能量曲线。网页支持三种积分器，C++ 实验另含显式欧拉法。

---

## 数值实验

两组实验均从 30° 释放最左侧小球，初始能量为 0.131429 J，仿真时长 4 s，采样间隔约 2 ms。

### 四种积分器的能量漂移

在无阻尼、恢复系数为 1 的条件下，以 5 µs 步长运行 80 万步。**RK4 的最大相对漂移为 0.0080%**，在本组测试中最低。

![四种积分器的相对能量误差](assets/integrator_energy_drift.svg)

| 积分器 | 终态能量 (J) | 最大相对漂移 | 终态相对误差 |
|---|---:|---:|---:|
| Explicit Euler | 0.411904 | 213.4040% | +2.134e+00 |
| Symplectic Euler | 0.131436 | 0.5844% | +5.110e-05 |
| Velocity Verlet | 0.131467 | 0.0317% | +2.915e-04 |
| RK4 | 0.131426 | 0.0080% | -2.197e-05 |

只看终态会低估能量波动。辛欧拉法的终态相对误差约为 0.0051%，采样点上的最大相对漂移却达到 0.5844%。

### C++ 与 MuJoCo 对照

末球摆角绝对值首次超过 5° 的采样时刻 **相差约 4 ms**。4 s 后，C++ 和 MuJoCo 的能量保留率分别为 **38.3% 和 21.0%**。

![首末球摆角及能量对比](assets/cpp_vs_mujoco.svg)

| 指标 | C++ | MuJoCo 3.17 | C++ − MuJoCo |
|---|---:|---:|---:|
| 末球首次摆过 5° | 0.406 s | 0.402 s | +0.004 s |
| 末球最大摆角 | 27.24° | 29.29° | -2.05° |
| 中间三球最大摆角（前 1.2 s） | 1.79° | 1.40° | +0.39° |
| 中间三球最大摆角（全程） | 4.36° | 4.99° | -0.63° |
| 终态能量（保留率） | 0.050311 J (38.3%) | 0.027605 J (21.0%) | — |

**对照条件**　多个参数同时变化，无法将能量差异归因于单一因素。

- [C++ 模型](engine/newton_cradle/cradle.hpp)采用辛欧拉法，步长 5 µs，静止间隙 0.1 mm，恢复系数 0.95，开启铰链阻尼和空气阻力。
- [MuJoCo 模型](models/newton_cradle_5.xml)采用 `implicitfast`，步长 30 µs，静止时相邻小球相切，铰链阻尼为零，`solref="0.00006 0.5"`。

两者均统计动能和重力势能，C++ 另计接触弹性势能。

---

## 物理模型

以摆角为广义坐标，将每个小球建模为绕 `+y` 轴摆动的刚性单摆。

$$
x_i = x_{p,i} - L \sin\theta_i, \qquad z_i = -L \cos\theta_i
$$

$$
I \ddot{\theta}_i = -m g L \sin\theta_i + \tau_{\text{contact},i} + \tau_{\text{air},i} - d_h \dot{\theta}_i, \qquad I = m L^2
$$

相邻挂点间距为 `2R + g₀`。当球心距 `d < 2R` 时，压缩量 `δ = 2R − d` 为正。法向接触力只取非负值，阻尼系数 `c` 由恢复系数 `e` 确定。

$$
F_n = \max\left(0, k\delta + c\dot{\delta}\right)
$$

$$
c = \frac{-2 \ln(e)\sqrt{k m_{\text{eff}}}}{\sqrt{\pi^2 + (\ln e)^2}}, \qquad m_{\text{eff}} = \frac{m}{2}
$$

当 `e = 1.0` 时，`c = 0`。系统总能量包含动能、重力势能和接触弹性势能。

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

## 快速开始

需要 Make 和 C++17 编译器。[GitHub Actions](.github/workflows/ci.yml) 在 Linux 和 macOS 上自动检查静态平衡、能量守恒、动量传递和能量耗散。

```bash
# 编译并运行单元测试
make test

# 运行默认仿真，生成 outputs/ 与 docs/index.html
make run
```

在浏览器打开 [docs/index.html](docs/index.html) 即可交互。也可从命令行指定初值和积分器。

```bash
# 拉起 2 球、初角 60°、恢复系数 0.98、使用 RK4
./engine/newton_cradle/newton_cradle --pulled 2 --angle 60 --e 0.98 --integrator rk4

# 两侧各拉起 1 球对称对撞
./engine/newton_cradle/newton_cradle --symmetric --angle 60

# 查看全部参数
./engine/newton_cradle/newton_cradle --help
```

用 Python 和 MuJoCo [复现动图与实验图](scripts/generate_benchmarks.py)。

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
./.venv/bin/python scripts/generate_benchmarks.py
```

---

<details>
<summary>目录结构</summary>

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

</details>
