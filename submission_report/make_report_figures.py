"""
make_report_figures.py - report figures built from the recorded test folders

    python3 submission_report/make_report_figures.py

Figure 1 (report): forward vs lateral trajectories, two subplots, same axis scale.
    Reads eval.csv and wheel_odom.csv of forward_vel_test/ and strafe_vel_test/ (recorded in the empty
    world); odometry errors over the whole log, as printed by plot_eval.py.

Figure 2 (report): odometry-only vs default PF, (a) Goal A, (b) Goal B, full arena, same scale.
    Reads rawSensors/{A,B}/eval.csv and default_pf/{A,B}/eval.csv. Estimate = loc_x/loc_y (what the
    robot navigated on); for odometry-only runs eval_logger.py fills loc with the wheel odometry.
    Also prints the Table 2 numbers with exactly the plot_eval.py formulas (whole log).

Figure 3 (report): Goal B position error vs time, default PF and the two parameter runs
    (default_pf/B, pf_numPart_50, pf_lasersig_05), plot_eval.py error formula.

Extra (oral exam only, not in the report): saturation_test/ speeds and wheel speeds against the limits.
Output: submission_report/figures/*.png and *.pdf (the PDF is vector, used by report.tex)
"""

import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "sim"))
from plot_eval import load, align                  # noqa: E402  (the handout's loader and odometry alignment)
from make_arena import BOXES, SPAWN               # noqa: E402  (walls, same as the Gazebo world)

FIG = os.path.join(HERE, "figures")
C_GT, C_OD, INK, INK2 = "#191919", "#257de0", "#191919", "#666666"
plt.rcParams.update({
    "font.size": 8, "axes.titlesize": 8.5, "axes.labelsize": 8, "legend.fontsize": 7,
    "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.edgecolor": INK2,
    "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6,
    "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
    "savefig.bbox": "tight", "savefig.pad_inches": 0.02, "pdf.fonttype": 42,
})


def motion_window(t, vx, vy, w, thr=0.02):
    """Start/end of the commanded motion (body speed above thr) and the steady speed."""
    moving = np.where((np.hypot(vx, vy) > thr) | (np.abs(w) > 0.05))[0]
    a, b = moving[0], moving[-1]
    core = moving[len(moving) // 5: -(len(moving) // 5) or None]          # skip the ramps
    return a, b, np.median(vx[core]), np.median(vy[core])


def load_trials(folders):
    """Part 1 trials over the whole eval.csv log: the same odometry errors plot_eval.py prints."""
    trials = []
    for folder in folders:
        e = load(os.path.join(folder, "eval.csv"))
        w = load(os.path.join(folder, "wheel_odom.csv"))
        a, b, vx, vy = motion_window(w["stamp"], w["vx"], w["vy"], w["w"])
        t_a, t_b = w["stamp"][a], w["stamp"][b]
        missed = max(0, e["stamp"][0] - t_a) + max(0, t_b - e["stamp"][-1])
        if missed > 0.1:
            print(f"NOTE {os.path.basename(folder)}: eval.csv misses {missed:.2f} s of the {t_b - t_a:.2f} s motion")
        gx, gy, gth = e["gt_x"], e["gt_y"], np.unwrap(e["gt_th"])
        ox, oy, _ = align(e["odom_x"], e["odom_y"], e["odom_th"], gx[0], gy[0], gth[0])
        err = np.hypot(ox - gx, oy - gy)
        trials.append(dict(name=os.path.basename(folder), speed=np.hypot(vx, vy), full=t_b - t_a,
                           log=e["stamp"][-1] - e["stamp"][0], gt=(gx, gy), od=(ox, oy),
                           mean=err.mean(), max=err.max(), final=err[-1], dth=gth[-1] - gth[0]))
    return trials


def draw_walls(ax):
    for _, cx, cy, sx, sy in BOXES:
        ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, color="#bdbdbd", lw=0, zorder=0))


def figure1():
    trials = load_trials([os.path.join(ROOT, d) for d in ("forward_vel_test", "strafe_vel_test")])
    titles = ["(a) Forward ($v_x$)", "(b) Lateral ($v_y$, right)"]
    span = 8.0                                               # same axis span in both subplots [m]

    fig, axes = plt.subplots(1, 2, figsize=(6.2, 3.25))      # recorded in sim/worlds/empty.world: no walls
    for ax, tr, title in zip(axes, trials, titles):
        (gx, gy), (ox, oy) = tr["gt"], tr["od"]
        ax.plot(gx, gy, color=C_GT, lw=1.6, label="ground truth")
        ax.plot(ox, oy, color=C_OD, lw=1.4, ls="--", label="wheel odometry")
        ax.plot(gx[0], gy[0], "o", ms=6, mfc="white", mec=INK, mew=1.5, label="start", zorder=4)
        ax.plot(gx[-1], gy[-1], "X", ms=7, color=INK, mec="white", mew=0.8, label="end", zorder=4)
        ax.plot(ox[-1], oy[-1], "X", ms=7, color=C_OD, mec="white", mew=0.8, zorder=4)
        allx, ally = np.concatenate([ox, gx]), np.concatenate([oy, gy])
        cx, cy = (allx.min() + allx.max()) / 2, (ally.min() + ally.max()) / 2
        ax.set_xlim(cx - span / 2, cx + span / 2)
        ax.set_ylim(cy - span / 2, cy + span / 2)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_title(title, loc="left")
    h, l = axes[0].get_legend_handles_labels()
    fig.legend(h, l, loc="lower center", ncol=len(l), bbox_to_anchor=(0.5, -0.01))
    fig.tight_layout(w_pad=2.0, rect=(0, 0.07, 1, 1))
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(FIG, f"fig1_forward_lateral.{ext}"), dpi=300)
    plt.close(fig)

    for tr in trials:
        dist = [np.hypot(x[-1] - x[0], y[-1] - y[0]) for x, y in (tr["gt"], tr["od"])]
        print(f"{tr['name']}: v = {tr['speed']:.3f} m/s, motion {tr['full']:.2f} s, log {tr['log']:.1f} s: "
              f"GT {dist[0]:.3f} m, odometry {dist[1]:.3f} m, odometry error mean {tr['mean']:.3f} max {tr['max']:.3f} "
              f"final {tr['final']:.3f} m ({100 * tr['final'] / dist[0]:.1f} %), GT heading {tr['dth']:+.4f} rad")
    return trials


def saturation_figure():
    """Oral-exam backup: body speeds and the four wheel speeds against the 12 / 20 rad/s limits."""
    w = load(os.path.join(ROOT, "saturation_test", "wheel_odom.csv"))
    t = w["stamp"] - w["stamp"][0]
    r, L = 0.05, 0.20
    vx, vy, om = w["vx"], w["vy"], w["w"]
    wheels = np.vstack([vx - vy - L * om, vx + vy + L * om, vx + vy - L * om, vx - vy + L * om]) / r

    fig, (a1, a2, a3) = plt.subplots(3, 1, sharex=True, figsize=(7.0, 5.0))
    a1.plot(t, vx, color="#257de0", label="$v_x$")
    a1.plot(t, vy, color="#f47230", label="$v_y$")
    a1.axhline(0.6, color=INK2, ls=":", lw=0.8)
    a1.set_ylabel("speed [m/s]")
    a1.legend(loc="upper left", ncol=2)
    a2.plot(t, om, color="#257de0")
    a2.axhline(3.0, color=INK2, ls=":", lw=0.8)
    a2.axhline(-3.0, color=INK2, ls=":", lw=0.8)
    a2.set_ylabel("ω [rad/s]")
    for k, (n, c, ls) in enumerate(zip(["FL", "FR", "RL", "RR"], ["#257de0", "#f47230", "#00b894", "#f2a600"],
                                       ["-", "-", "--", "--"])):
        a3.plot(t, wheels[k], color=c, ls=ls, lw=1, label=n)
    for lim, ls, txt in ((12, "--", "software scaling 12 rad/s"), (20, "-.", "motor clamp 20 rad/s")):
        a3.axhline(lim, color=INK2, ls=ls, lw=0.8)
        a3.axhline(-lim, color=INK2, ls=ls, lw=0.8)
        a3.text(t[0], lim, txt, va="bottom", color=INK2, fontsize=6.5)
    a3.set_ylim(-23, 23)
    a3.set_ylabel("wheel speed [rad/s]")
    a3.set_xlabel("time [s]")
    a3.legend(loc="lower left", ncol=4)
    a1.set_title("Saturation test (wheel odometry): wheel speeds are capped at 12 rad/s, ratios kept", loc="left")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "extra_saturation_test.png"), dpi=200)
    plt.close(fig)
    peak = np.abs(wheels).max(axis=0)
    print(f"saturation_test: max wheel {peak.max():.2f} rad/s, max |vx| {np.abs(vx).max():.3f} m/s, "
          f"max |ω| {np.abs(om).max():.2f} rad/s, {np.mean(peak > 11.76) * 100:.1f}% of samples at the 12 rad/s cap")


GOALS = {"A": (-0.10, 0.10), "B": (3.90, 2.10)}
CONFIGS = [("rawSensors", "odometry only", "#f47230"), ("default_pf", "default PF", "#257de0")]


def table2_stats(path, goal):
    """Same numbers plot_eval.py prints, plus the final GT distance to the goal."""
    d = load(path)
    e_loc = np.hypot(d["loc_x"] - d["gt_x"], d["loc_y"] - d["gt_y"])
    ox, oy, _ = align(d["odom_x"], d["odom_y"], d["odom_th"], d["gt_x"][0], d["gt_y"][0], d["gt_th"][0])
    e_odom = np.hypot(ox - d["gt_x"], oy - d["gt_y"])
    return dict(d=d, mean=e_loc.mean(), max=e_loc.max(), odom_final=e_odom[-1],
                gt_goal=np.hypot(d["gt_x"][-1] - goal[0], d["gt_y"][-1] - goal[1]),
                est_goal=np.hypot(d["loc_x"][-1] - goal[0], d["loc_y"][-1] - goal[1]),
                dur=d["stamp"][-1] - d["stamp"][0])


def figure2():
    fig, axes = plt.subplots(1, 2, figsize=(7.0, 3.15))
    rows = []
    for ax, (g, title) in zip(axes, [("A", "(a) Goal A"), ("B", "(b) Goal B")]):
        draw_walls(ax)
        for folder, label, col in CONFIGS:
            st = table2_stats(os.path.join(ROOT, folder, g, "eval.csv"), GOALS[g])
            d = st["d"]
            ax.plot(d["gt_x"], d["gt_y"], color=col, lw=1.5, zorder=2, label=f"{label}: ground truth")
            ax.plot(d["loc_x"], d["loc_y"], color=col, lw=1.2, ls=(0, (3, 1.5)), label=f"{label}: estimate",
                    zorder=4 if folder == "rawSensors" else 3)   # estimates above all ground truth
            ax.plot(d["gt_x"][-1], d["gt_y"][-1], "X", ms=6.5, color=col, mec="white", mew=0.7, zorder=5,
                    label="end (ground truth)" if folder == "default_pf" else None)
            rows.append((g, label, st))
        ax.plot(*SPAWN[:2], "o", ms=6.5, mfc="white", mec=INK, mew=1.5, zorder=6, label="start")
        ax.plot(*GOALS[g], "*", ms=11, color=INK, mec="white", mew=0.6, zorder=6, label="goal")
        ax.set_xlim(-5.1, 5.1)
        ax.set_ylim(-4.1, 4.1)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_title(title, loc="left")
    # one legend: end marker in neutral ink so it reads as a marker, not a configuration
    h, l = axes[1].get_legend_handles_labels()
    order = [l.index(k) for k in ("odometry only: ground truth", "odometry only: estimate",
                                  "default PF: ground truth", "default PF: estimate", "start", "goal")]
    from matplotlib.lines import Line2D
    hh = [h[i] for i in order] + [Line2D([], [], ls="", marker="X", ms=6.5, color=INK2, mec="white")]
    ll = [l[i] for i in order] + ["end"]
    fig.legend(hh, ll, loc="lower center", ncol=4, bbox_to_anchor=(0.5, -0.02))
    fig.tight_layout(w_pad=1.5, rect=(0, 0.12, 1, 1))
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(FIG, f"fig2_goalA_goalB.{ext}"), dpi=300)
    plt.close(fig)

    print("\nTable 2 (plot_eval.py formulas, whole log):")
    print(f"{'goal':4} {'configuration':14} {'mean':>6} {'max':>6} {'GT->goal':>9} {'est->goal':>9} {'odom final':>10} {'log s':>6}")
    for g, label, st in rows:
        print(f"{g:4} {label:14} {st['mean']:6.3f} {st['max']:6.3f} {st['gt_goal']:9.3f} {st['est_goal']:9.3f} "
              f"{st['odom_final']:10.3f} {st['dur']:6.1f}")


FIG3_RUNS = [("default_pf/B", "default PF ($N$ = 500, laser_sig = 0.1)", "#257de0", "-"),
             ("pf_numPart_50", "num_particles = 50", "#8e5cd9", "-"),
             ("pf_lasersig_05", "PF laser_sig = 0.5", "#00a887", "-")]


def figure3():
    """Goal B localization error vs elapsed time (from the start of each eval.csv, as plot_eval.py does)."""
    fig, ax = plt.subplots(figsize=(6.6, 2.35))
    print("\nFigure 3 / Table 2 rows (Goal B):")
    for folder, label, col, ls in FIG3_RUNS:
        st = table2_stats(os.path.join(ROOT, folder, "eval.csv"), GOALS["B"])
        d = st["d"]
        t = d["stamp"] - d["stamp"][0]
        e = np.hypot(d["loc_x"] - d["gt_x"], d["loc_y"] - d["gt_y"])
        ax.plot(t, e, color=col, ls=ls, lw=1.0, label=f"{label}: mean {st['mean']:.3f} m, max {st['max']:.3f} m")
        print(f"  {folder:14} mean {st['mean']:.3f} max {st['max']:.3f} GT->goal {st['gt_goal']:.3f} "
              f"t(max) {t[e.argmax()]:.1f} s, >0.1 m for {(e > 0.1).sum() * 0.1:.1f} s")
    ax.set_xlim(0, None)
    ax.set_ylim(0, None)
    ax.set_xlabel("elapsed simulation time [s]")
    ax.set_ylabel("position error [m]")
    ax.legend(loc="upper right")
    fig.tight_layout()
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(FIG, f"fig3_goalB_error.{ext}"), dpi=300)
    plt.close(fig)


if __name__ == "__main__":
    os.makedirs(FIG, exist_ok=True)
    figure1()
    figure2()
    figure3()
    saturation_figure()
    print(f"figures written to {FIG}")
