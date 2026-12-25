"""Static trajectory overview with a shared clock for motion and fit diagnostics."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap
import numpy as np

INK, TEAL, BLUE, ALERT = "#162f44", "#007d77", "#315abe", "#c4521b"
PAPER, GRID, GREY = "#f4f7fa", "#d1dde6", "#4b6378"


def plot(path, time, counts, pose):
    xy = pose["positions"][:, :2] - pose["positions"][0, :2]
    speed = np.linalg.norm(pose["velocity"][:, :2], axis=1)
    rmse = pose["fit_rmse_mm"]
    peak = rmse.argmax()
    fig = plt.figure(figsize=(12, 5.5), facecolor=PAPER)
    grid = fig.add_gridspec(3, 2, width_ratios=[1, 2.6], left=.07, right=.965,
                            top=.865, bottom=.135, wspace=.29, hspace=.65)
    route = fig.add_subplot(grid[:, 0])
    panels = [fig.add_subplot(grid[i, 1]) for i in range(3)]
    for ax in [route, *panels]:
        ax.set_facecolor(PAPER)
        ax.tick_params(length=0, pad=6, colors=GREY, labelsize=10)
        ax.spines[:].set_visible(False)
        ax.grid(color=GRID, linewidth=.65)
        ax.set_axisbelow(True)

    # Preserve equal axis scales on narrow return paths. Colour follows elapsed time.
    route.set_aspect("equal", adjustable="datalim")
    segments = np.stack([xy[:-1], xy[1:]], axis=1)
    cmap = LinearSegmentedColormap.from_list("route", [BLUE, TEAL, "#bd591f"])
    route.add_collection(LineCollection(segments, array=time[:-1], cmap=cmap, linewidths=3.3))
    route.scatter(*xy[0], s=62, color=BLUE, edgecolors=PAPER, zorder=3)
    route.scatter(*xy[-1], s=62, color=ALERT, marker="s", edgecolors=PAPER, zorder=3)
    route.margins(.09)
    route.autoscale_view()
    route.set_xlabel("X from start (m)", color=GREY, labelpad=7)
    route.set_ylabel("Y from start (m)", color=GREY)
    route.set_title("XY trajectory", loc="left", color=INK, weight="bold", pad=20, fontsize=13)
    route.text(1, 1.065, "● Start", transform=route.transAxes, ha="right", color=BLUE)
    route.text(1, 1.012, "■ End", transform=route.transAxes, ha="right", color=ALERT)
    for i, (ax, name, label) in enumerate(zip(
            panels, ["Planar speed", "Visible markers", "Marker fit RMSE"],
            [f"peak {speed.max():.3f} m/s", f"{(counts < 10).sum():,} partial frames",
             f"peak {rmse[peak]:.2f} mm at {time[peak]:.2f} s"])):
        ax.set_title(name, fontsize=12, color=INK, loc="left", weight="bold", pad=9)
        ax.set_title(label, fontsize=10.5, color=GREY, loc="right", pad=9)
        ax.set_xlim(0, time[-1])
        ax.tick_params(labelbottom=i == 2)
    panels[0].plot(time, speed, color=TEAL, lw=1.35)
    panels[0].fill_between(time, speed, color=TEAL, alpha=.085)
    panels[0].set_ylim(0, speed.max() * 1.12 + 1e-6)
    panels[0].set_ylabel("m/s", color=GREY)
    panels[1].step(time, counts, color=BLUE, lw=1.15, where="post")
    panels[1].set_yticks([3, 6, 8, 10])
    panels[1].set_ylim(2.7, 10.4)
    panels[2].plot(time, rmse, color=TEAL, lw=.8)
    high = rmse > 5
    panels[2].scatter(time[high], rmse[high], color=ALERT, s=14, zorder=3)
    panels[2].set_ylim(0, rmse.max() * 1.12 + 1e-6)
    panels[2].set_ylabel("mm", color=GREY)
    panels[2].set_xlabel("Elapsed time (s)", color=GREY, labelpad=7)
    fig.savefig(path, dpi=150, metadata={"Software": "nav_trajectory"})
    plt.close(fig)
