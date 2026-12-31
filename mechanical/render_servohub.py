"""Render studio 7:5 cover and exploded assembly PNGs for ServoHub-8 from FreeCAD STL meshes."""
import os
import struct
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STL_DIR = os.path.join(ROOT, "mechanical", "stl")
IMG_DIR = os.path.join(ROOT, "docs", "img")
os.makedirs(IMG_DIR, exist_ok=True)


def load_stl(path: str) -> np.ndarray:
    with open(path, "rb") as f:
        f.read(80)
        n_tris = struct.unpack("<I", f.read(4))[0]
        f.seek(0, os.SEEK_END)
        if f.tell() == 84 + n_tris * 50:
            f.seek(84)
            dt = np.dtype([("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("a", "<u2")])
            return np.frombuffer(f.read(n_tris * 50), dtype=dt)["v"].astype(np.float64)
    tris, cur = [], []
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            s = line.strip()
            if s.startswith("vertex"):
                _, x, y, z = s.split()
                cur.append([float(x), float(y), float(z)])
                if len(cur) == 3:
                    tris.append(cur)
                    cur = []
    return np.asarray(tris, dtype=np.float64)


def make_box(x0, y0, z0, dx, dy, dz):
    x1, y1, z1 = x0 + dx, y0 + dy, z0 + dz
    v = np.array([
        [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
        [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
    ], dtype=np.float64)
    faces = [
        [0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6],
        [0, 4, 5], [0, 5, 1], [2, 6, 7], [2, 7, 3],
        [0, 3, 7], [0, 7, 4], [1, 5, 6], [1, 6, 2],
    ]
    return v[faces]


def shade(tris, rgb, light=(0.45, -0.50, 0.74)):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n = n / (np.linalg.norm(n, axis=1, keepdims=True) + 1e-12)
    lv = np.asarray(light, dtype=np.float64)
    lv = lv / np.linalg.norm(lv)
    inten = 0.44 + 0.56 * np.clip(np.abs(n @ lv), 0.0, 1.0)
    return np.clip(inten[:, None] * np.asarray(rgb)[None, :], 0.0, 1.0)


COLORS = {
    "tray":    (0.20, 0.23, 0.28),  # Carbon matte robot chassis tray
    "shroud":  (0.78, 0.16, 0.22),  # Safety crimson protective shroud
    "pcb":     (0.11, 0.28, 0.56),  # Deep cobalt blue robotics PCB
    "banks":   (0.88, 0.72, 0.22),  # Gold-pin 8-ch servo headers
    "ind":     (0.35, 0.38, 0.42),  # 10uH 4A power inductor
    "esp":     (0.76, 0.80, 0.85),  # ESP32-C3 RF shield
}


def load_scene():
    return {
        "tray":   load_stl(os.path.join(STL_DIR, "ServoHub-8_01_Chassis_Tray.stl")),
        "shroud": load_stl(os.path.join(STL_DIR, "ServoHub-8_02_Protective_Shroud.stl")),
        "pcb":    make_box(0.0, 0.0, 6.0, 80.0, 52.0, 1.6),
        "banks":  np.concatenate([make_box(20.0, 40.5, 7.6, 12.0, 7.5, 8.5), make_box(48.0, 40.5, 7.6, 12.0, 7.5, 8.5)], axis=0),
        "ind":    make_box(24.5, 8.0, 7.6, 7.0, 7.0, 4.5),
        "esp":    make_box(46.0, 8.0, 7.6, 14.0, 14.0, 3.2),
    }


def draw_unified(ax, meshes, shifts=None):
    shifts = shifts or {}
    all_t, all_c = [], []
    for k, tris in meshes.items():
        t = tris + np.asarray(shifts.get(k, (0.0, 0.0, 0.0)), dtype=np.float64)
        all_t.append(t)
        all_c.append(shade(t, COLORS[k]))
    poly = Poly3DCollection(
        np.concatenate(all_t, axis=0),
        facecolors=np.concatenate(all_c, axis=0),
        edgecolors=(0.04, 0.05, 0.08, 0.06),
        linewidths=0.14,
    )
    poly.set_sort_zpos(0)
    ax.add_collection3d(poly)


def set_axes(ax, xl, yl, zl):
    ax.set_xlim(*xl); ax.set_ylim(*yl); ax.set_zlim(*zl)
    ax.set_box_aspect([xl[1] - xl[0], yl[1] - yl[0], zl[1] - zl[0]])
    ax.axis("off")


def main():
    m = load_scene()
    # 1. Cover 7:5 (1400x1000)
    fig = plt.figure(figsize=(14, 10), dpi=100, facecolor="#101218")
    ax = fig.add_axes([-0.03, 0.08, 1.06, 0.80], projection="3d", facecolor="#101218")
    draw_unified(ax, m)
    ax.view_init(elev=28, azim=-55)
    set_axes(ax, (-18, 98), (-10, 62), (-4, 28))
    fig.text(0.04, 0.925, "ServoHub-8", color="#f8fafc", fontsize=34, fontweight="bold")
    fig.text(0.04, 0.88, "8-Channel Robotics Servo Controller with INA219 Stall-Current Cutoff & MPU6050 6-DOF IMU", color="#9ca3af", fontsize=13.5)
    badges = [
        ("8-Ch 12-Bit PCA9685 PWM", "#1e293b", "#e2e8f0"),
        ("TPS54302 5V/3A + INA219 OCP", "#3b141a", "#fb7185"),
        ("0 ERC / 0 DRC (KiCad 10)", "#123528", "#4ade80"),
        ("0.0 mm³ Collision (FreeCAD)", "#1e293b", "#38bdf8"),
    ]
    bx = 0.04
    for txt, bg, fg in badges:
        fig.text(bx, 0.036, f"  {txt}  ", color=fg, fontsize=11, fontweight="bold",
                 bbox=dict(boxstyle="round,pad=0.45", facecolor=bg, edgecolor=fg, linewidth=0.9))
        bx += 0.235
    fig.savefig(os.path.join(IMG_DIR, "servohub_cover_7x5.png"), dpi=100, facecolor=fig.get_facecolor())
    plt.close(fig)

    # 2. Exploded Assembly (1400x900)
    fig = plt.figure(figsize=(14, 9), dpi=100, facecolor="#101319")
    ax = fig.add_axes([0.0, 0.04, 0.72, 0.84], projection="3d", facecolor="#101319")
    sh = {
        "tray":   (0.0, 0.0, -8.0),
        "pcb":    (0.0, 0.0, 12.0),
        "banks":  (0.0, 0.0, 12.0),
        "ind":    (0.0, 0.0, 12.0),
        "esp":    (0.0, 0.0, 12.0),
        "shroud": (0.0, 0.0, 32.0),
    }
    draw_unified(ax, m, shifts=sh)
    ax.view_init(elev=25, azim=-52)
    set_axes(ax, (-18, 98), (-10, 62), (-14, 58))
    fig.text(0.035, 0.93, "ServoHub-8 — Exploded Robotics Controller Assembly", color="#f8fafc", fontsize=21, fontweight="bold")
    fig.text(0.035, 0.892, "80x52 mm 2-Layer KiCad 10 PCB + M3 Chassis-Mount Enclosure (0.0 mm³ Collision)", color="#9ca3af", fontsize=12)
    items = [
        ("Safety Crimson Shroud", "8-ch servo bay, buck cooling vents & E-Stop port", "#fb7185"),
        ("8x 3-Pin Servo Banks", "PCA9685 12-bit PWM (0-7) + hardware OE_N E-Stop", "#fbbf24"),
        ("ServoHub-8 2-Layer PCB", "80x52 mm Cobalt FR-4, 0 ERC / 0 DRC, 27 LCSC parts", "#60a5fa"),
        ("TPS54302 5V/3A + INA219", "2S-3S LiPo buck + 20mΩ stall-current shunt", "#94a3b8"),
        ("ESP32-C3 + MPU6050 IMU", "S-Curve kinematics + 6-DOF pitch/roll stabilization", "#cbd5e1"),
        ("M3 Robot Chassis Tray", "4x external M3 mounting ears + 4x M3 brass inserts", "#64748b"),
    ]
    fig.text(0.73, 0.81, "ROBOTICS STACKUP", color="#f8fafc", fontsize=13, fontweight="bold")
    y = 0.75
    for t, d, c in items:
        fig.text(0.73, y, f"■  {t}", color=c, fontsize=11, fontweight="bold")
        fig.text(0.748, y - 0.026, d, color="#94a3b8", fontsize=9.2)
        y -= 0.105
    fig.savefig(os.path.join(IMG_DIR, "servohub_exploded.png"), dpi=100, facecolor=fig.get_facecolor())
    plt.close(fig)
    print("SERVOHUB_RENDERS_OK")


if __name__ == "__main__":
    main()
