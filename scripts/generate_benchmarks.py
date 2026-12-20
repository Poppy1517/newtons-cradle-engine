#!/usr/bin/env python3
"""Generate monochrome SVG benchmark & preview graphics (zero matplotlib dependency):
  0. assets/cradle_preview.svg
     Declarative SMIL-animated monochrome vector preview of the 5-ball Newton's
     cradle driven directly by C++17 simulation trajectories (θ₀ = 60°, e = 0.95).
  1. assets/integrator_energy_drift.svg
     Relative energy error (E(t) - E0) / E0 across four integrators in the
     conservative limit (e = 1.0, hinge damping = 0, air drag = 0, dt = 5 us).
  2. assets/cpp_vs_mujoco.svg
     Trajectory and mechanical energy comparison between the standalone C++17
     soft-contact engine and MuJoCo (models/newton_cradle_5.xml).

Run with the project virtualenv:
  ./.venv/bin/python scripts/generate_benchmarks.py
"""

from __future__ import annotations

import csv
import math
import subprocess
import tempfile
from pathlib import Path
from typing import Sequence

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ENGINE_DIR = ROOT / "engine" / "newton_cradle"
ENGINE_BIN = ENGINE_DIR / "newton_cradle"
MJCF_PATH = ROOT / "models" / "newton_cradle_5.xml"
ASSETS_DIR = ROOT / "assets"


def ensure_engine_built() -> None:
    if not ENGINE_BIN.exists():
        subprocess.run(["make", "-C", str(ENGINE_DIR), "all"], check=True)


def run_cpp_csv(
    tmp_dir: Path,
    *,
    integrator: str,
    restitution: float,
    damping: str,
    duration: float = 4.0,
    dt: float = 5e-6,
    sample_dt: float = 0.002,
    pulled: int = 1,
    symmetric: bool = False,
    angle_deg: float = 30.0,
) -> dict[str, np.ndarray]:
    tag = "sym" if symmetric else f"p{pulled}"
    sub = tmp_dir / f"{integrator}_{restitution}_{damping}_{tag}"
    sub.mkdir(parents=True, exist_ok=True)
    cmd = [
        str(ENGINE_BIN),
        "--integrator",
        integrator,
        "--e",
        str(restitution),
        "--damping",
        damping,
        "--duration",
        str(duration),
        "--dt",
        str(dt),
        "--sample-dt",
        str(sample_dt),
        "--pulled",
        str(pulled),
        "--angle",
        str(angle_deg),
        "--out-dir",
        str(sub),
        "--csv-only",
    ]
    if symmetric:
        cmd.append("--symmetric")
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    csv_path = sub / "newton_cradle_engine.csv"
    with csv_path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    data: dict[str, np.ndarray] = {}
    for key in rows[0].keys():
        data[key] = np.array([float(r[key]) for r in rows], dtype=np.float64)
    return data


def run_mujoco(duration: float = 4.0, sample_dt: float = 0.002) -> dict[str, np.ndarray]:
    model = mujoco.MjModel.from_xml_path(str(MJCF_PATH))
    data = mujoco.MjData(model)

    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "release")
    if key_id >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_id)
    else:
        mujoco.mj_resetData(model, data)
        data.qpos[0] = math.radians(30.0)
    mujoco.mj_forward(model, data)

    # Match C++ potential energy zero-reference: hanging straight down (theta = 0)
    L = 0.5
    m = 0.2
    g = 9.81

    def sample_energy() -> tuple[float, float, float]:
        ke = float(np.sum(0.5 * m * (L * data.qvel) ** 2))
        pe = float(np.sum(m * g * L * (1.0 - np.cos(data.qpos))))
        return ke, pe, ke + pe

    ts = [0.0]
    thetas = [data.qpos.copy()]
    kes, pes, es = [], [], []
    ke0, pe0, e0 = sample_energy()
    kes.append(ke0)
    pes.append(pe0)
    es.append(e0)

    next_sample = sample_dt
    dt = model.opt.timestep
    while data.time + 0.5 * dt < duration:
        mujoco.mj_step(model, data)
        if data.time + 0.5 * dt >= next_sample or data.time + 1e-12 >= duration:
            ts.append(float(data.time))
            thetas.append(data.qpos.copy())
            ke, pe, et = sample_energy()
            kes.append(ke)
            pes.append(pe)
            es.append(et)
            next_sample += sample_dt

    theta_arr = np.vstack(thetas)
    out = {
        "t": np.array(ts, dtype=np.float64),
        "kinetic": np.array(kes, dtype=np.float64),
        "potential": np.array(pes, dtype=np.float64),
        "total_energy": np.array(es, dtype=np.float64),
    }
    for i in range(theta_arr.shape[1]):
        out[f"theta{i}"] = theta_arr[:, i]
    return out


def xml_escape(text: str) -> str:
    return (
        text.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def polyline_path(
    xs: np.ndarray,
    ys: np.ndarray,
    map_x,
    map_y,
    max_points: int = 1200,
) -> str:
    n = len(xs)
    if n > max_points:
        idx = np.linspace(0, n - 1, max_points).astype(int)
        xs = xs[idx]
        ys = ys[idx]
    cmds = []
    for i, (xv, yv) in enumerate(zip(xs, ys)):
        prefix = "M" if i == 0 else "L"
        cmds.append(f"{prefix}{map_x(xv):.2f},{map_y(yv):.2f}")
    return " ".join(cmds)


def nice_ticks(vmin: float, vmax: float, count: int = 5) -> list[float]:
    if vmax <= vmin:
        return [vmin]
    span = vmax - vmin
    raw = span / max(1, count - 1)
    mag = 10.0 ** math.floor(math.log10(raw))
    norm = raw / mag
    if norm <= 1.0:
        step = 1.0 * mag
    elif norm <= 2.0:
        step = 2.0 * mag
    elif norm <= 2.5:
        step = 2.5 * mag
    elif norm <= 5.0:
        step = 5.0 * mag
    else:
        step = 10.0 * mag
    start = math.floor(vmin / step) * step
    end = math.ceil(vmax / step) * step
    ticks = []
    v = start
    while v <= end + 1e-12 * step:
        ticks.append(round(v, 10))
        v += step
    return ticks


def render_integrator_svg(
    out_path: Path,
    results: dict[str, dict[str, np.ndarray]],
) -> None:
    W, H = 860, 410
    pad_l, pad_r, pad_t, pad_b = 76, 30, 66, 60
    pw = W - pad_l - pad_r
    ph = H - pad_t - pad_b

    # Compute relative energy error in %
    specs = [
        ("explicit", "Explicit Euler", "#888888", "2,3", 1.5),
        ("symplectic", "Symplectic Euler", "#444444", "7,4", 1.6),
        ("rk4", "RK4", "#666666", "10,3,2,3", 1.6),
        ("verlet", "Velocity Verlet", "#111111", "", 2.0),
    ]

    t_max = max(float(r["t"][-1]) for r in results.values())
    all_err = []
    stats_lines = []
    for key, label, *_ in specs:
        e = results[key]["total_energy"]
        e0 = e[0]
        rel_pct = (e - e0) / e0 * 100.0
        all_err.append(rel_pct)
        max_abs = float(np.max(np.abs(rel_pct)))
        final_val = float(rel_pct[-1])
        stats_lines.append((key, label, max_abs, final_val))

    # Main panel plots full range; inset zooms into [-0.45%, +0.45%] for stable integrators
    # Wait: Explicit Euler grows massively (~+80% or more), so symlog or 2 side-by-side panels
    # makes BOTH Explicit Euler divergence AND Verlet vs RK4 vs Symplectic crystal clear!
    gap = 56
    lw = (pw - gap) * 0.44
    rw = (pw - gap) * 0.56
    rx0 = pad_l + lw + gap

    def draw_panel(
        x0: float,
        panel_w: float,
        title: str,
        keys_subset: Sequence[tuple],
        y_min: float,
        y_max: float,
        y_fmt: str,
        y_unit: str,
    ) -> list[str]:
        els: list[str] = []
        mx = lambda t: x0 + (t / t_max) * panel_w
        my = lambda v: pad_t + ph - ((v - y_min) / (y_max - y_min)) * ph

        els.append(
            f'<text x="{x0:.1f}" y="{pad_t - 12}" font-size="12" font-weight="600" '
            f'fill="#111111">{xml_escape(title)}</text>'
        )

        # Y grid & ticks
        for tv in nice_ticks(y_min, y_max, 5):
            if tv < y_min - 1e-9 or tv > y_max + 1e-9:
                continue
            yp = my(tv)
            stroke = "#cccccc" if abs(tv) < 1e-9 else "#eeeeee"
            sw = "1.1" if abs(tv) < 1e-9 else "1"
            els.append(
                f'<line x1="{x0:.1f}" y1="{yp:.2f}" x2="{x0 + panel_w:.1f}" y2="{yp:.2f}" '
                f'stroke="{stroke}" stroke-width="{sw}"/>'
            )
            els.append(
                f'<text x="{x0 - 8:.1f}" y="{yp + 4:.2f}" font-size="10.5" '
                f'text-anchor="end" fill="#555555" font-family="ui-monospace, Menlo, monospace">'
                f'{format(tv, y_fmt)}</text>'
            )

        # X grid & ticks
        for tx in [0.0, 1.0, 2.0, 3.0, 4.0]:
            if tx > t_max + 1e-9:
                continue
            xp = mx(tx)
            els.append(
                f'<line x1="{xp:.2f}" y1="{pad_t}" x2="{xp:.2f}" y2="{pad_t + ph}" '
                f'stroke="#f0f0f0" stroke-width="1"/>'
            )
            els.append(
                f'<text x="{xp:.2f}" y="{pad_t + ph + 17}" font-size="10.5" '
                f'text-anchor="middle" fill="#555555" font-family="ui-monospace, Menlo, monospace">'
                f'{tx:.0f}s</text>'
            )

        # Frame
        els.append(
            f'<rect x="{x0:.1f}" y="{pad_t}" width="{panel_w:.1f}" height="{ph}" '
            f'fill="none" stroke="#bbbbbb" stroke-width="1"/>'
        )

        # Axis unit label
        els.append(
            f'<text x="{x0 - 8:.1f}" y="{pad_t - 12}" font-size="10" text-anchor="end" '
            f'fill="#666666">{xml_escape(y_unit)}</text>'
        )

        # Series
        for key, _label, color, dash, width in keys_subset:
            r = results[key]
            e = r["total_energy"]
            rel_pct = (e - e[0]) / e[0] * 100.0
            rel_pct = np.clip(rel_pct, y_min, y_max)
            d = polyline_path(r["t"], rel_pct, mx, my)
            da = f' stroke-dasharray="{dash}"' if dash else ""
            els.append(
                f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}"'
                f'{da} stroke-linejoin="round"/>'
            )
        return els

    # Determine panel limits from actual measured data
    all_max_pct = max(float(np.max((r["total_energy"] - r["total_energy"][0]) / r["total_energy"][0] * 100.0)) for r in results.values())
    all_min_pct = min(float(np.min((r["total_energy"] - r["total_energy"][0]) / r["total_energy"][0] * 100.0)) for r in results.values())
    left_ticks = nice_ticks(min(0.0, all_min_pct), all_max_pct * 1.05, 5)
    left_min, left_max = left_ticks[0], left_ticks[-1]

    stable_keys = ["symplectic", "rk4", "verlet"]
    st_min = min(float(np.min((results[k]["total_energy"] - results[k]["total_energy"][0]) / results[k]["total_energy"][0] * 100.0)) for k in stable_keys)
    st_max = max(float(np.max((results[k]["total_energy"] - results[k]["total_energy"][0]) / results[k]["total_energy"][0] * 100.0)) for k in stable_keys)
    span = max(st_max - st_min, 1e-4)
    rticks = nice_ticks(st_min - 0.12 * span, st_max + 0.12 * span, 5)
    right_min, right_max = rticks[0], rticks[-1]

    svg: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
        f'style="font-family: Helvetica Neue, Helvetica, PingFang SC, sans-serif; background:#ffffff;">',
        f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
        '<text x="28" y="28" font-size="14" font-weight="600" fill="#111111">'
        '四种积分器相对能量误差（e = 1.0，无阻尼，Δt = 5 µs）</text>',
    ]

    svg.extend(
        draw_panel(
            pad_l, lw,
            "全部积分器",
            specs, left_min, left_max, ".0f", "(%)"
        )
    )
    svg.extend(
        draw_panel(
            rx0, rw,
            "放大视图",
            [s for s in specs if s[0] != "explicit"],
            right_min, right_max, ".2f", "(%)"
        )
    )

    # Bottom legend with measured peak errors
    ly = H - 22
    legend_x = [28.0, 232.0, 456.0, 636.0]
    for (key, label, color, dash, width), lx in zip(specs, legend_x):
        e = results[key]["total_energy"]
        max_abs = float(np.max(np.abs((e - e[0]) / e[0] * 100.0)))
        da = f' stroke-dasharray="{dash}"' if dash else ""
        svg.append(
            f'<line x1="{lx:.1f}" y1="{ly - 4}" x2="{lx + 20:.1f}" y2="{ly - 4}" '
            f'stroke="{color}" stroke-width="{width}"{da}/>'
        )
        txt = f"{label} (max {max_abs:.3g}%)"
        svg.append(
            f'<text x="{lx + 26:.1f}" y="{ly}" font-size="10.8" fill="#111111">{xml_escape(txt)}</text>'
        )

    svg.append("</svg>")
    out_path.write_text("\n".join(svg), encoding="utf-8")


def render_comparison_svg(
    out_path: Path,
    cpp: dict[str, np.ndarray],
    mj: dict[str, np.ndarray],
) -> None:
    W, H = 860, 520
    pad_l, pad_r = 66, 28
    pw = W - pad_l - pad_r
    t_max = float(min(cpp["t"][-1], mj["t"][-1]))

    # Top panel: ball 0 and ball 4 angles (deg)
    t1_y, p1_h = 68, 198
    # Bottom panel: total mechanical energy (J)
    t2_y, p2_h = 318, 162

    cpp_t0 = np.degrees(cpp["theta0"])
    cpp_t4 = np.degrees(cpp["theta4"])
    mj_t0 = np.degrees(mj["theta0"])
    mj_t4 = np.degrees(mj["theta4"])

    ang_min = min(float(np.min(cpp_t0)), float(np.min(cpp_t4)), float(np.min(mj_t0)), float(np.min(mj_t4)))
    ang_max = max(float(np.max(cpp_t0)), float(np.max(cpp_t4)), float(np.max(mj_t0)), float(np.max(mj_t4)))
    ang_ticks = nice_ticks(ang_min - 2.0, ang_max + 2.0, 5)
    a_min, a_max = ang_ticks[0], ang_ticks[-1]

    e_max = max(float(np.max(cpp["total_energy"])), float(np.max(mj["total_energy"])))
    e_ticks = nice_ticks(0.0, e_max * 1.08, 5)
    en_min, en_max = 0.0, e_ticks[-1]

    mx = lambda t: pad_l + (t / t_max) * pw
    my1 = lambda v: t1_y + p1_h - ((v - a_min) / (a_max - a_min)) * p1_h
    my2 = lambda v: t2_y + p2_h - ((v - en_min) / (en_max - en_min)) * p2_h

    svg: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
        f'style="font-family: Helvetica Neue, Helvetica, PingFang SC, sans-serif; background:#ffffff;">',
        f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
        '<text x="28" y="28" font-size="14" font-weight="600" fill="#111111">'
        'C++ 引擎 vs MuJoCo（θ₀ = 30°）</text>',
    ]

    # Top panel header + legend
    svg.append(
        f'<text x="{pad_l}" y="{t1_y - 11}" font-size="12" font-weight="600" fill="#111111">'
        '摆角 (deg)</text>'
    )
    leg1 = [
        ("C++ 左球", "#111111", "", 1.7),
        ("C++ 右球", "#111111", "6,3", 1.5),
        ("MuJoCo 左球", "#888888", "", 1.4),
        ("MuJoCo 右球", "#888888", "3,3", 1.4),
    ]
    lx = W - pad_r - 392
    for label, color, dash, width in leg1:
        da = f' stroke-dasharray="{dash}"' if dash else ""
        svg.append(
            f'<line x1="{lx}" y1="{t1_y - 15}" x2="{lx + 18}" y2="{t1_y - 15}" '
            f'stroke="{color}" stroke-width="{width}"{da}/>'
        )
        svg.append(
            f'<text x="{lx + 23}" y="{t1_y - 11}" font-size="10.5" fill="#333333">{xml_escape(label)}</text>'
        )
        lx += 98

    # Top panel grid
    for tv in ang_ticks:
        if tv < a_min - 1e-9 or tv > a_max + 1e-9:
            continue
        yp = my1(tv)
        stroke = "#cccccc" if abs(tv) < 1e-9 else "#eeeeee"
        svg.append(
            f'<line x1="{pad_l}" y1="{yp:.2f}" x2="{pad_l + pw}" y2="{yp:.2f}" '
            f'stroke="{stroke}" stroke-width="1"/>'
        )
        svg.append(
            f'<text x="{pad_l - 8}" y="{yp + 4:.2f}" font-size="10.5" text-anchor="end" '
            f'fill="#555555" font-family="ui-monospace, Menlo, monospace">{tv:.0f}°</text>'
        )
    for tx in np.arange(0.0, t_max + 0.01, 0.5):
        xp = mx(tx)
        svg.append(
            f'<line x1="{xp:.2f}" y1="{t1_y}" x2="{xp:.2f}" y2="{t1_y + p1_h}" '
            f'stroke="#f0f0f0" stroke-width="1"/>'
        )
        svg.append(
            f'<text x="{xp:.2f}" y="{t1_y + p1_h + 15}" font-size="10" text-anchor="middle" '
            f'fill="#666666" font-family="ui-monospace, Menlo, monospace">{tx:.1f}s</text>'
        )
    svg.append(
        f'<rect x="{pad_l}" y="{t1_y}" width="{pw}" height="{p1_h}" fill="none" stroke="#bbbbbb" stroke-width="1"/>'
    )

    # Top panel series (draw MuJoCo behind C++)
    svg.append(f'<path d="{polyline_path(mj["t"], mj_t0, mx, my1)}" fill="none" stroke="#888888" stroke-width="1.4"/>')
    svg.append(f'<path d="{polyline_path(mj["t"], mj_t4, mx, my1)}" fill="none" stroke="#888888" stroke-width="1.4" stroke-dasharray="3,3"/>')
    svg.append(f'<path d="{polyline_path(cpp["t"], cpp_t0, mx, my1)}" fill="none" stroke="#111111" stroke-width="1.7"/>')
    svg.append(f'<path d="{polyline_path(cpp["t"], cpp_t4, mx, my1)}" fill="none" stroke="#111111" stroke-width="1.5" stroke-dasharray="6,3"/>')

    # Bottom panel header + legend
    svg.append(
        f'<text x="{pad_l}" y="{t2_y - 11}" font-size="12" font-weight="600" fill="#111111">'
        '总能量 (J)</text>'
    )
    svg.append(f'<line x1="{W - pad_r - 168}" y1="{t2_y - 15}" x2="{W - pad_r - 146}" y2="{t2_y - 15}" stroke="#111111" stroke-width="1.9"/>')
    svg.append(f'<text x="{W - pad_r - 140}" y="{t2_y - 11}" font-size="10.5" fill="#333333">C++</text>')
    svg.append(f'<line x1="{W - pad_r - 86}" y1="{t2_y - 15}" x2="{W - pad_r - 64}" y2="{t2_y - 15}" stroke="#666666" stroke-width="1.6" stroke-dasharray="6,4"/>')
    svg.append(f'<text x="{W - pad_r - 58}" y="{t2_y - 11}" font-size="10.5" fill="#333333">MuJoCo</text>')

    for tv in e_ticks:
        if tv > en_max + 1e-9:
            continue
        yp = my2(tv)
        svg.append(
            f'<line x1="{pad_l}" y1="{yp:.2f}" x2="{pad_l + pw}" y2="{yp:.2f}" '
            f'stroke="#eeeeee" stroke-width="1"/>'
        )
        svg.append(
            f'<text x="{pad_l - 8}" y="{yp + 4:.2f}" font-size="10.5" text-anchor="end" '
            f'fill="#555555" font-family="ui-monospace, Menlo, monospace">{tv:.3f}</text>'
        )
    for tx in np.arange(0.0, t_max + 0.01, 0.5):
        xp = mx(tx)
        svg.append(
            f'<line x1="{xp:.2f}" y1="{t2_y}" x2="{xp:.2f}" y2="{t2_y + p2_h}" '
            f'stroke="#f0f0f0" stroke-width="1"/>'
        )
        svg.append(
            f'<text x="{xp:.2f}" y="{t2_y + p2_h + 16}" font-size="10.5" text-anchor="middle" '
            f'fill="#555555" font-family="ui-monospace, Menlo, monospace">{tx:.1f}s</text>'
        )
    svg.append(
        f'<rect x="{pad_l}" y="{t2_y}" width="{pw}" height="{p2_h}" fill="none" stroke="#bbbbbb" stroke-width="1"/>'
    )

    svg.append(f'<path d="{polyline_path(mj["t"], mj["total_energy"], mx, my2)}" fill="none" stroke="#666666" stroke-width="1.6" stroke-dasharray="6,4"/>')
    svg.append(f'<path d="{polyline_path(cpp["t"], cpp["total_energy"], mx, my2)}" fill="none" stroke="#111111" stroke-width="1.9"/>')

    svg.append("</svg>")
    out_path.write_text("\n".join(svg), encoding="utf-8")


def render_animated_preview_svg(
    out_path: Path,
    panels: Sequence[tuple[str, dict[str, np.ndarray]]],
) -> None:
    """Render a compact 2x2 grid of SMIL-animated Newton's cradle scenes."""
    W, H = 760, 400
    cell_w = W / 2.0
    cell_h = H / 2.0

    n = 5
    L, R, rest_gap = 0.5, 0.01, 1.0e-4
    vis_rod = 0.13
    spacing = 2.0 * R + rest_gap
    pivots = [(i - (n - 1) / 2.0) * spacing for i in range(n)]

    bar_z = -L + vis_rod
    max_drag_rad = math.radians(68.0)
    x_pad = vis_rod * math.sin(max_drag_rad) + 2.0 * R
    z_top = bar_z + 0.020
    z_bot = bar_z - vis_rod - 2.2 * R
    min_x, max_x = pivots[0] - x_pad, pivots[-1] + x_pad
    pad_x, pad_top, pad_bot = 18.0, 32.0, 14.0
    scale = min(
        (cell_w - 2 * pad_x) / (max_x - min_x),
        (cell_h - pad_top - pad_bot) / (z_top - z_bot),
    )
    rod_px = vis_rod * scale
    ball_r = R * scale
    bar_half = (pivots[-1] - pivots[0]) * 0.5 + 0.055

    hold_sec = 0.35

    svg: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
        f'style="font-family: Helvetica Neue, Helvetica, PingFang SC, sans-serif; background:#ffffff;">',
        f'<rect x="0.5" y="0.5" width="{W - 1}" height="{H - 1}" fill="#ffffff" stroke="#dddddd" stroke-width="1"/>',
        # Clean hairline 2x2 grid dividers
        f'<line x1="{cell_w:.1f}" y1="0" x2="{cell_w:.1f}" y2="{H}" stroke="#e5e5e5" stroke-width="1"/>',
        f'<line x1="0" y1="{cell_h:.1f}" x2="{W}" y2="{cell_h:.1f}" stroke="#e5e5e5" stroke-width="1"/>',
    ]

    for idx, (label, sim) in enumerate(panels):
        col = idx % 2
        row = idx // 2
        x_off = col * cell_w
        y_off = row * cell_h

        ox = x_off + (cell_w - (min_x + max_x) * scale) / 2.0
        oy = y_off + pad_top + ((cell_h - pad_top - pad_bot) + (z_top + z_bot) * scale) / 2.0
        to_x = lambda x: ox + x * scale
        to_y = lambda z: oy - z * scale

        bar_y = to_y(bar_z)
        rest_y = bar_y + rod_px

        t_arr = sim["t"]
        sim_dur = float(t_arr[-1])
        total_dur = hold_sec + sim_dur
        key_times = ["0"] + [f"{(hold_sec + float(tv)) / total_dur:.4f}" for tv in t_arr]
        key_times[-1] = "1"
        kt_str = ";".join(key_times)

        svg.append(
            f'<text x="{x_off + 16:.1f}" y="{y_off + 22:.1f}" font-size="12" font-weight="500" '
            f'fill="#111111">{xml_escape(label)}</text>'
        )
        svg.append(
            f'<line x1="{to_x(-bar_half):.1f}" y1="{bar_y:.2f}" x2="{to_x(bar_half):.1f}" y2="{bar_y:.2f}" '
            f'stroke="#111111" stroke-width="2.5"/>'
        )

        for i in range(n):
            px_i = to_x(pivots[i])
            degs = np.degrees(sim[f"theta{i}"])
            vals = [f"{float(degs[0]):.2f} {px_i:.2f} {bar_y:.2f}"] + [
                f"{float(d):.2f} {px_i:.2f} {bar_y:.2f}" for d in degs
            ]
            val_str = ";".join(vals)
            svg.append("<g>")
            svg.append(
                f'  <line x1="{px_i:.2f}" y1="{bar_y:.2f}" x2="{px_i:.2f}" y2="{rest_y:.2f}" '
                f'stroke="#111111" stroke-width="1.15"/>'
            )
            svg.append(
                f'  <circle cx="{px_i:.2f}" cy="{rest_y:.2f}" r="{ball_r:.2f}" '
                f'fill="#ffffff" stroke="#111111" stroke-width="1.35"/>'
            )
            svg.append(
                f'  <animateTransform attributeName="transform" type="rotate" '
                f'values="{val_str}" keyTimes="{kt_str}" dur="{total_dur:.2f}s" repeatCount="indefinite"/>'
            )
            svg.append("</g>")
            svg.append(f'<circle cx="{px_i:.2f}" cy="{bar_y:.2f}" r="1.9" fill="#111111"/>')

    svg.append("</svg>")
    out_path.write_text("\n".join(svg), encoding="utf-8")


def summarize_cradle(name: str, data: dict[str, np.ndarray]) -> dict[str, float]:
    t = data["t"]
    th4_deg = np.degrees(data["theta4"])
    mid_max = max(float(np.max(np.abs(np.degrees(data[f"theta{i}"])))) for i in (1, 2, 3))
    first_mask = np.abs(th4_deg) > 5.0
    t_first = float(t[np.argmax(first_mask)]) if np.any(first_mask) else float("nan")
    # First swing window: t <= 1.2 s
    early = t <= 1.2
    mid_first = max(float(np.max(np.abs(np.degrees(data[f"theta{i}"][early])))) for i in (1, 2, 3))
    e0 = float(data["total_energy"][0])
    e_end = float(data["total_energy"][-1])
    peak_right = float(np.max(np.abs(th4_deg)))
    print(
        f"[{name}] E0={e0:.6f} J  E_end={e_end:.6f} J ({100.0 * e_end / e0:.1f}% kept)  "
        f"t_transfer={t_first:.3f} s  peak|theta4|={peak_right:.2f} deg  "
        f"max|mid|(<1.2s)={mid_first:.2f} deg  max|mid|(4s)={mid_max:.2f} deg"
    )
    return {
        "e0": e0,
        "e_end": e_end,
        "t_first": t_first,
        "peak_right": peak_right,
        "mid_first": mid_first,
        "mid_max": mid_max,
    }


def main() -> None:
    ensure_engine_built()
    ASSETS_DIR.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)

        print("=== Generating 2x2 Animated Vector Preview (θ0=60°, e=0.95, damping=on, 3.05 s) ===")
        preview_panels = [
            ("拉 1 球 (60°)", run_cpp_csv(tmp_dir, integrator="symplectic", restitution=0.95, damping="on", duration=3.05, sample_dt=0.03, pulled=1, angle_deg=60.0)),
            ("拉 2 球 (60°)", run_cpp_csv(tmp_dir, integrator="symplectic", restitution=0.95, damping="on", duration=3.05, sample_dt=0.03, pulled=2, angle_deg=60.0)),
            ("拉 3 球 (60°)", run_cpp_csv(tmp_dir, integrator="symplectic", restitution=0.95, damping="on", duration=3.05, sample_dt=0.03, pulled=3, angle_deg=60.0)),
            ("两侧各 1 球 (60°)", run_cpp_csv(tmp_dir, integrator="symplectic", restitution=0.95, damping="on", duration=3.05, sample_dt=0.03, symmetric=True, angle_deg=60.0)),
        ]
        out_prev = ASSETS_DIR / "cradle_preview.svg"
        render_animated_preview_svg(out_prev, preview_panels)
        print(f"Wrote {out_prev}")

        print("\n=== Experiment A: Integrator Energy Drift (e=1.0, damping=off, dt=5e-6, 4.0 s) ===")
        integrators = ["explicit", "symplectic", "verlet", "rk4"]
        ig_results: dict[str, dict[str, np.ndarray]] = {}
        for ig in integrators:
            r = run_cpp_csv(tmp_dir, integrator=ig, restitution=1.0, damping="off", duration=4.0)
            ig_results[ig] = r
            e = r["total_energy"]
            rel = (e - e[0]) / e[0]
            print(
                f"  [{ig:10s}] E0={e[0]:.6f} J  E_end={e[-1]:.6f} J  "
                f"max|dE|/E0={np.max(np.abs(rel)):.3e} ({np.max(np.abs(rel)) * 100:.4f}%)  "
                f"final dE/E0={rel[-1]:+.3e}"
            )

        out_ig = ASSETS_DIR / "integrator_energy_drift.svg"
        render_integrator_svg(out_ig, ig_results)
        print(f"Wrote {out_ig}")

        print("\n=== Experiment B: Standalone C++17 Engine vs MuJoCo 3.17 (4.0 s) ===")
        cpp_res = run_cpp_csv(tmp_dir, integrator="symplectic", restitution=0.95, damping="on", duration=4.0)
        mj_res = run_mujoco(duration=4.0)

        s_cpp = summarize_cradle("C++17", cpp_res)
        s_mj = summarize_cradle("MuJoCo", mj_res)
        print(
            f"[Delta] t_transfer={s_cpp['t_first'] - s_mj['t_first']:+.3f} s  "
            f"peak|theta4|={s_cpp['peak_right'] - s_mj['peak_right']:+.2f} deg"
        )

        # Also check C++ with damping=off & e=0.95 for reference
        cpp_nodamp = run_cpp_csv(tmp_dir, integrator="symplectic", restitution=0.95, damping="off", duration=4.0)
        summarize_cradle("C++17 (no hinge/air drag)", cpp_nodamp)

        out_cmp = ASSETS_DIR / "cpp_vs_mujoco.svg"
        render_comparison_svg(out_cmp, cpp_res, mj_res)
        print(f"Wrote {out_cmp}")


if __name__ == "__main__":
    main()
