#!/usr/bin/env python3
"""把 arm_plan 生成的轨迹播放成三维动画（自带投影，不依赖 mpl_toolkits）。

用法:
    python3 tools/view.py out/trajectory.csv
    python3 tools/view.py out/trajectory.csv --save out/traj.gif
    python3 tools/view.py out/trajectory.csv --static
    python3 tools/view.py out/trajectory.csv --az 60 --el 25

原理：把三维点先绕 z 轴转 az，再绕 x 轴抬 el，然后丢掉深度，直接画在 2D 画布上。
这样任何 matplotlib 版本都能跑，也顺便看清"等轴测投影"是怎么回事。
"""
import sys
import numpy as np
import matplotlib

SAVE = "--save" in sys.argv
matplotlib.use("Agg" if SAVE or "--static" in sys.argv else "TkAgg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter


def load(path, n_q=5):
    data = np.loadtxt(path, delimiter=",", skiprows=1)
    if data.ndim == 1:
        data = data[None, :]
    n_pts = (data.shape[1] - 4 - n_q) // 3
    return (data[:, 0], data[:, 4:4 + n_q],
            data[:, 4 + n_q:].reshape(len(data), n_pts, 3), data[:, 1:4])


def projector(az_deg, el_deg):
    az, el = np.radians(az_deg), np.radians(el_deg)
    Rz = np.array([[np.cos(az), -np.sin(az), 0.0],
                   [np.sin(az),  np.cos(az), 0.0],
                   [0.0, 0.0, 1.0]])
    Rx = np.array([[1.0, 0.0, 0.0],
                   [0.0, np.cos(el), -np.sin(el)],
                   [0.0, np.sin(el),  np.cos(el)]])
    R = Rx @ Rz

    def proj(pts):
        p = np.atleast_2d(pts) @ R.T
        return p[:, 0], p[:, 2]      # 屏幕横轴 = 转后的 x，纵轴 = 转后的 z
    return proj


def main():
    args = sys.argv[1:]
    path = "out/trajectory.csv"
    for a in args:
        if not a.startswith("--") and a.endswith(".csv"):
            path = a
            break
    save = None
    if "--save" in args:
        i = args.index("--save")
        save = args[i + 1] if i + 1 < len(args) else "out/traj.gif"
    az = float(args[args.index("--az") + 1]) if "--az" in args else 35.0
    el = float(args[args.index("--el") + 1]) if "--el" in args else 20.0
    static = "--static" in args

    t, q, pts, tcp = load(path)
    print(f"{path}: {len(t)} 个点，骨架 {pts.shape[1]} 节")
    print(f"末端起点 {np.round(tcp[0], 4)}   终点 {np.round(tcp[-1], 4)}")
    print(f"关节最小 {np.round(q.min(0), 3)}   最大 {np.round(q.max(0), 3)}")

    proj = projector(az, el)

    fig, ax = plt.subplots(figsize=(7, 6))
    ax.set_aspect("equal")
    ax.set_xlabel("screen X")
    ax.set_ylabel("screen Z")
    ax.grid(alpha=0.25)
    ax.set_title("")

    # 地面网格（z = 0），顺便收集屏幕坐标用来定视窗
    corners = []
    for gx in np.arange(-0.2, 0.61, 0.1):
        seg = np.array([[gx, -0.3, 0.0], [gx, 0.3, 0.0]])
        xs, ys = proj(seg)
        ax.plot(xs, ys, color="0.9", lw=0.6, zorder=0)
        corners.append(np.c_[xs, ys])
    for gy in np.arange(-0.3, 0.31, 0.1):
        seg = np.array([[-0.2, gy, 0.0], [0.6, gy, 0.0]])
        xs, ys = proj(seg)
        ax.plot(xs, ys, color="0.9", lw=0.6, zorder=0)
        corners.append(np.c_[xs, ys])

    # 底座立柱：地面 -> 肩关节
    bx_, by_ = proj(np.array([[0.125, 0.0, 0.0], [0.125, 0.0, 0.2035]]))
    ax.plot(bx_, by_, color="0.45", lw=4, solid_capstyle="butt", zorder=2)

    # 末端轨迹（背景）
    tx, ty = proj(tcp)
    ax.plot(tx, ty, color="0.7", lw=1.2, zorder=1, label="TCP path")
    ax.scatter([tx[-1]], [ty[-1]], color="red", s=45, zorder=5, label="target")

    arm_line, = ax.plot([], [], "-o", color="tab:blue", lw=2.2, ms=5, zorder=3, label="arm")
    ax.legend(loc="upper left", fontsize=8)

    # 用所有骨架点 + 网格角点定视窗，保证整条臂都在画面里
    sx, sy = proj(pts.reshape(-1, 3))
    bx = np.concatenate([sx, tx, np.vstack(corners)[:, 0]])
    by = np.concatenate([sy, ty, np.vstack(corners)[:, 1]])
    mx = 0.04 * (bx.max() - bx.min() + 1e-6)
    my = 0.04 * (by.max() - by.min() + 1e-6)
    ax.set_xlim(bx.min() - mx, bx.max() + mx)
    ax.set_ylim(by.min() - my, by.max() + my)

    def update(i):
        x, y = proj(pts[i])
        arm_line.set_data(x, y)
        ax.set_title(f"t = {t[i]:.2f} s    TCP = ({tcp[i,0]:.3f}, {tcp[i,1]:.3f}, {tcp[i,2]:.3f})")
        return arm_line,

    if static:
        update(len(t) // 2)
        fig.tight_layout()
        fig.savefig("out/traj_static.png", dpi=130, bbox_inches="tight")
        print("已保存 out/traj_static.png")
        return

    anim = FuncAnimation(fig, update, frames=len(t), interval=40, blit=False)
    if save:
        anim.save(save, writer=PillowWriter(fps=25))
        print(f"已保存 {save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()