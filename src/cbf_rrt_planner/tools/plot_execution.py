#!/usr/bin/env python3
"""
Planned vs driven path of the runs recorded by record_execution.py (README_EXPERIMENTS.md, §5).

    python3 src/cbf_rrt_planner/tools/plot_execution.py [DIR] --map maps/map_u.yaml [--label cbf]

For every <label>_<n>_plan.csv + <label>_<n>_driven.csv in DIR (default
src/cbf_rrt_planner/benchmark/experiments/execution) writes <label>_<n>.png: the map, the plan,
the driven trajectory with the robot footprint (real heading) every 0.3 m and the pose of the
smallest clearance. summary.csv (also printed) holds per run:

  plan_fp_clearance    minimum footprint clearance of the plan, footprint along the path tangent
                       (the same metric as min_footprint_clearance of cbf_benchmark / planner_node)
  driven_fp_clearance  the same, but for the driven poses with their recorded heading
  max_dev, mean_dev    distance of the driven positions from the plan polyline
  goal_error           distance of the last driven position from the end of the plan
  plan_length, driven_length [m], duration [s]

The driven trajectory is the robot's TF pose estimate, not ground truth. Clearances are measured
on the map without inflation; unknown cells count as obstacles. Needs numpy, matplotlib, Pillow.
"""

import argparse
import csv
import glob
import math
import os

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from PIL import Image

from plot_benchmark import footprint_poses, load_map, rectangle


# ---------------------------------------------------------------------------------------------
# map and clearance: ports of map_loader.cpp and path_clearance.cpp

class Grid:
    def __init__(self, yaml_path, occupied_threshold=65):
        meta = {}
        with open(yaml_path) as f:
            for line in f:
                line = line.split("#", 1)[0]
                if ":" in line:
                    k, v = line.split(":", 1)
                    if v.strip():
                        meta[k.strip()] = v.strip().strip("'\"")
        image = meta["image"]
        if not os.path.isabs(image):
            image = os.path.join(os.path.dirname(yaml_path), image)
        img = Image.open(image)
        maxval = 65535.0 if img.mode.startswith("I") else 255.0
        pixels = np.asarray(img if img.mode.startswith("I") else img.convert("L"), dtype=float)
        mode = meta.get("mode", "trinary")
        if mode == "raw":
            cells = np.where(pixels <= 100, pixels, -1)
        else:
            shade = pixels / maxval
            occ = shade if int(meta.get("negate", "0")) else 1.0 - shade
            ot, ft = float(meta["occupied_thresh"]), float(meta["free_thresh"])
            middle = np.rint((occ - ft) / (ot - ft) * 100.0) if mode == "scale" else -1
            cells = np.where(occ > ot, 100, np.where(occ < ft, 0, middle))
        cells = cells[::-1]                               # row 0 = bottom of the map, as in C++
        self.obstacle = (cells < 0) | (cells >= occupied_threshold)
        self.res = float(meta["resolution"])
        self.ox, self.oy = [float(v) for v in meta["origin"].strip("[]").split(",")[:2]]
        self.height, self.width = cells.shape


def box_distance(px, py, hx, hy):
    """signed distance from points (in the box frame) to a centred box, < 0 inside"""
    qx, qy = np.abs(px) - hx, np.abs(py) - hy
    return np.where((qx > 0) | (qy > 0), np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)), np.maximum(qx, qy))


def pose_clearance(g, x, y, yaw, length, width, radius):
    """minimum distance from the footprint (length x width, centred at x, y, heading yaw) to an
    obstacle cell, capped at radius"""
    half_l, half_w, half_c = length / 2, width / 2, g.res / 2
    span = int(math.ceil((radius + math.hypot(half_l, half_w)) / g.res)) + 1
    col0, row0 = int(math.floor((x - g.ox) / g.res)), int(math.floor((y - g.oy) / g.res))
    r0, r1 = max(0, row0 - span), min(g.height - 1, row0 + span)
    c0, c1 = max(0, col0 - span), min(g.width - 1, col0 + span)
    if r0 > r1 or c0 > c1:
        return radius
    rr, cc = np.nonzero(g.obstacle[r0:r1 + 1, c0:c1 + 1])
    if not len(rr):
        return radius
    dx = g.ox + (cc + c0 + 0.5) * g.res - x
    dy = g.oy + (rr + r0 + 0.5) * g.res - y
    cos, sin = math.cos(yaw), math.sin(yaw)
    best = np.full(dx.shape, np.inf)
    for k in range(4):
        # cell corner in the robot frame vs the footprint, footprint corner vs the cell
        cx = dx + (half_c if k & 1 else -half_c)
        cy = dy + (half_c if k & 2 else -half_c)
        best = np.minimum(best, box_distance(cos * cx + sin * cy, -sin * cx + cos * cy, half_l, half_w))
        lx, ly = (half_l if k & 1 else -half_l), (half_w if k & 2 else -half_w)
        best = np.minimum(best, box_distance(cos * lx - sin * ly - dx, sin * lx + cos * ly - dy, half_c, half_c))
    return min(radius, float(best.min()))


def plan_profile(g, path, length, width, radius):
    """(distance along the path, footprint clearance) at the samples of computePathClearance:
    every segment sampled every map resolution including both ends, heading = segment tangent"""
    out, yaw, s0 = [], 0.0, 0.0
    for (x1, y1), (x2, y2) in zip(path[:-1], path[1:]):
        seg = math.hypot(x2 - x1, y2 - y1)
        if seg > 1e-9:
            yaw = math.atan2(y2 - y1, x2 - x1)
        n = max(1, math.ceil(seg / g.res))
        for s in range(n + 1):
            t = s / n
            out.append((s0 + t * seg,
                        pose_clearance(g, x1 + t * (x2 - x1), y1 + t * (y2 - y1), yaw, length, width, radius)))
        s0 += seg
    return np.array(out).reshape(-1, 2)


def plan_clearance(g, path, length, width, radius):
    """min footprint clearance along a polyline (the same metric as min_footprint_clearance)"""
    prof = plan_profile(g, path, length, width, radius)
    return min(radius, float(prof[:, 1].min())) if len(prof) else radius


# ---------------------------------------------------------------------------------------------

def distance_to_polyline(points, path):
    a, b = path[:-1], path[1:]
    ab = b - a
    denom = np.maximum((ab ** 2).sum(1), 1e-12)
    t = np.clip(((points[:, None, :] - a[None]) * ab[None]).sum(2) / denom[None], 0, 1)
    closest = a[None] + t[..., None] * ab[None]
    return np.linalg.norm(points[:, None, :] - closest, axis=2).min(1)


def length_of(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def read(path, cols):
    with open(path, newline="") as f:
        return np.array([[float(r[c]) for c in cols] for r in csv.DictReader(f)]).reshape(-1, len(cols))


def every(driven, step):
    """indices of the driven poses spaced at least 'step' metres along the trajectory"""
    keep, acc = [0], 0.0
    for i in range(1, len(driven)):
        acc += math.hypot(*(driven[i, :2] - driven[i - 1, :2]))
        if acc >= step:
            keep.append(i)
            acc = 0.0
    return keep


def plot_run(name, plan, driven, clear, m, shown, extent, args, out):
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.imshow(shown, cmap="gray", vmin=0, vmax=1, extent=extent, origin="upper", interpolation="nearest")
    for i in every(driven, args.footprint_step):
        x, y, yaw = driven[i]
        ax.add_patch(Polygon(rectangle(x, y, yaw, *args.footprint), closed=True, facecolor="tab:orange",
                             edgecolor="tab:orange", alpha=0.18, linewidth=0.6))
    ax.plot(plan[:, 0], plan[:, 1], color="tab:blue", linewidth=2, label="plan (/planned_path)")
    ax.plot(driven[:, 0], driven[:, 1], color="tab:orange", linewidth=1.6,
            label=f"driven (TF {args.base_frame}), footprint every {args.footprint_step:g} m")
    i = int(np.argmin(clear))
    ax.add_patch(Polygon(rectangle(*driven[i], *args.footprint), closed=True, fill=False,
                         edgecolor="red", linewidth=1.6, label=f"smallest clearance {clear[i]:.3f} m"))
    ax.plot(*plan[0], "go", markersize=9, label="start")
    ax.plot(*plan[-1], "r*", markersize=15, label="goal")
    pts = np.vstack([plan, driven[:, :2]])
    ax.set_xlim(pts[:, 0].min() - 1, pts[:, 0].max() + 1)
    ax.set_ylim(pts[:, 1].min() - 1, pts[:, 1].max() + 1)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m] (map frame)")
    ax.set_ylabel("y [m]")
    ax.set_title(f"{name}: footprint clearance plan {m['plan_fp_clearance']:.3f} m, driven "
                 f"{m['driven_fp_clearance']:.3f} m; deviation max {m['max_dev']:.3f} m, mean "
                 f"{m['mean_dev']:.3f} m; goal error {m['goal_error']:.3f} m", fontsize="medium")
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)


LABEL_COLORS = {"baseline": "#d62728", "cbf": "#2ca02c"}


def label_color(label, i):
    return LABEL_COLORS.get(label, plt.get_cmap("tab10")(i % 10))


def group_by_goal(runs, tol):
    """runs whose plans end within tol of each other belong to the same goal"""
    groups = []
    for r in runs:
        for g in groups:
            if np.linalg.norm(g[0]["plan"][-1] - r["plan"][-1]) <= tol:
                g.append(r)
                break
        else:
            groups.append([r])
    return groups


def plot_goal(k, members, shown, extent, args, out):
    """one goal: (a) plans and driven trajectories of every label over the map, (b) footprint
    clearance along the travelled distance"""
    from analyze_experiments import style, figsize
    style()
    labels = sorted({m["label"] for m in members})
    fig, (ax, axc) = plt.subplots(1, 2, figsize=figsize(6.8, 3.0), constrained_layout=True,
                                  gridspec_kw={"width_ratios": [1, 1.25]})
    ax.imshow(shown, cmap="gray", vmin=0, vmax=1, extent=extent, origin="upper", interpolation="nearest")
    for i, lab in enumerate(labels):
        col = label_color(lab, i)
        runs = [m for m in members if m["label"] == lab]
        for j, m in enumerate(runs):
            ax.plot(m["plan"][:, 0], m["plan"][:, 1], "--", color=col,
                    label=f"{lab}: planned" if j == 0 else None)
            ax.plot(m["driven"][:, 0], m["driven"][:, 1], "-", color=col, linewidth=1, alpha=0.7,
                    label=f"{lab}: driven ({len(runs)}x)" if j == 0 else None)
            axc.plot(m["plan_prof"][:, 0], m["plan_prof"][:, 1], "--", color=col,
                     label=f"{lab}: planned" if j == 0 else None)
            axc.plot(m["driven_s"], m["clear"], "-", color=col, linewidth=1, alpha=0.7,
                     label=f"{lab}: driven" if j == 0 else None)
        worst = min(runs, key=lambda m: m["clear"].min())
        w = int(np.argmin(worst["clear"]))
        ax.add_patch(Polygon(rectangle(*worst["driven"][w], *args.footprint), closed=True, fill=False,
                             edgecolor=col, linewidth=1.5))
    start, goal = members[0]["plan"][0], members[0]["plan"][-1]
    ax.plot(*start, "o", color="gold", markeredgecolor="black", markersize=8, label="start")
    ax.plot(*goal, "*", color="gold", markeredgecolor="black", markersize=14, label="goal")
    pts = np.vstack([np.vstack([m["plan"], m["driven"][:, :2]]) for m in members])
    lo, hi = pts.min(0) - 0.8, pts.max(0) + 0.8
    half = 0.5 * max(hi - lo) * np.array([0.75, 0.75])
    mid = 0.5 * (lo + hi)
    lo, hi = np.minimum(lo, mid - half), np.maximum(hi, mid + half)
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("(a) planned and driven paths\n(outline: pose of the smallest clearance)")
    axc.axhline(0, color="black", linewidth=1)
    axc.set_xlabel("distance travelled [m]")
    axc.set_ylabel("footprint clearance [m]")
    axc.set_ylim(bottom=min(0.0, min(m["clear"].min() for m in members)) - 0.05,
                 top=min(args.search_radius, 1.2))
    axc.set_title("(b) footprint clearance along the path")
    h, l = ax.get_legend_handles_labels()
    fig.legend(h, l, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3)
    fig.savefig(out, dpi=300, bbox_inches="tight")
    fig.savefig(os.path.splitext(out)[0] + ".pdf", bbox_inches="tight")
    plt.close(fig)
    print(f"figure: {out} (+ .pdf)")


def goal_table(groups, out_dir):
    """per goal and label: medians over the runs, as text and as a LaTeX table"""
    from analyze_experiments import write_tex
    print(f"\n{'goal':<5} {'label':<10} {'runs':>4} {'plan cl':>8} {'driven cl (min)':>16} {'drop':>7} "
          f"{'max dev':>8} {'goal err':>8} {'contact':>7}")
    tex = []
    for k, members in enumerate(groups):
        gx, gy = members[0]["plan"][-1]
        for lab in sorted({m["label"] for m in members}):
            runs = [m for m in members if m["label"] == lab]
            pc = float(np.median([m["m"]["plan_fp_clearance"] for m in runs]))
            dc = [m["m"]["driven_fp_clearance"] for m in runs]
            drop = float(np.median([m["m"]["plan_fp_clearance"] - m["m"]["driven_fp_clearance"] for m in runs]))
            dev = float(np.median([m["m"]["max_dev"] for m in runs]))
            ge = float(np.median([m["m"]["goal_error"] for m in runs]))
            contact = sum(c <= 0.0 for c in dc)
            print(f"{k:<5} {lab:<10} {len(runs):>4} {pc:>8.3f} {np.median(dc):>8.3f} ({min(dc):.3f}) "
                  f"{drop:>7.3f} {dev:>8.3f} {ge:>8.3f} {contact:>7}")
            tex.append([f"{k} ({gx:.1f}, {gy:.1f})", lab, f"{len(runs)}", f"{pc:.3f}",
                        f"{np.median(dc):.3f} ({min(dc):.3f})", f"{drop:.3f}", f"{dev:.3f}", f"{ge:.3f}", f"{contact}"])
        tex.append("midrule")
    if tex:
        tex.pop()
        write_tex(os.path.join(out_dir, "execution.tex"),
                  "Planned vs driven footprint clearance (medians over the runs of each goal and planner).",
                  "tab:execution", ["Goal", "Planner", "Runs", "Planned [m]", "Driven [m] (min)", "Drop [m]",
                                    "Max dev. [m]", "Goal err. [m]", "Contacts"], tex, align="llrrrrrrr",
                  note="Driven: footprint clearance of the recorded poses (pose estimate, not ground truth). "
                       "Drop: planned minus driven clearance. Max dev.: largest distance of the driven positions "
                       "from the planned path. Contacts: runs with a driven clearance $\\leq 0$.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dir", nargs="?", default=os.path.join("src", "cbf_rrt_planner", "benchmark", "experiments", "execution"))
    ap.add_argument("--map", required=True, help="map yaml the robot drove on (without inflation)")
    ap.add_argument("--label", help="only runs with this label")
    ap.add_argument("--base-frame", default="base_link", help="only for the legend")
    ap.add_argument("--footprint", type=float, nargs=2, default=[0.33, 0.28], metavar=("LENGTH", "WIDTH"))
    ap.add_argument("--footprint-step", type=float, default=0.3, help="spacing of drawn footprints [m]")
    ap.add_argument("--search-radius", type=float, default=2.0, help="clearances are capped at this [m]")
    ap.add_argument("--goal-tol", type=float, default=0.3, help="plans ending this close belong to one goal [m]")
    args = ap.parse_args()

    grid = Grid(args.map)
    shown, extent = load_map(args.map)
    runs = sorted(f[:-len("_plan.csv")] for f in glob.glob(os.path.join(args.dir, "*_plan.csv")))
    if args.label:
        runs = [r for r in runs if os.path.basename(r).rsplit("_", 1)[0] == args.label]
    rows, data = [], []
    for run in runs:
        name = os.path.basename(run)
        plan = read(run + "_plan.csv", ["x", "y"])
        driven_t = read(run + "_driven.csv", ["t", "x", "y", "yaw"]) if os.path.exists(run + "_driven.csv") else np.empty((0, 4))
        if len(plan) < 2 or len(driven_t) < 2:
            print(f"{name}: plan or driven trajectory missing/too short - skipped")
            continue
        driven = driven_t[:, 1:]
        L, W = args.footprint
        clear = np.array([pose_clearance(grid, x, y, yaw, L, W, args.search_radius) for x, y, yaw in driven])
        dev = distance_to_polyline(driven[:, :2], plan)
        prof = plan_profile(grid, plan, L, W, args.search_radius)
        m = {
            "run": name,
            "plan_length": length_of(plan),
            "driven_length": length_of(driven[:, :2]),
            "duration": driven_t[-1, 0] - driven_t[0, 0],
            "plan_fp_clearance": min(args.search_radius, float(prof[:, 1].min())),
            "driven_fp_clearance": float(clear.min()),
            "max_dev": float(dev.max()),
            "mean_dev": float(dev.mean()),
            "goal_error": float(np.linalg.norm(driven[-1, :2] - plan[-1])),
        }
        rows.append(m)
        plot_run(name, plan, driven, clear, m, shown, extent, args, run + ".png")
        steps = np.linalg.norm(np.diff(driven[:, :2], axis=0), axis=1)
        data.append({"name": name, "label": name.rsplit("_", 1)[0], "plan": plan, "driven": driven,
                     "clear": clear, "driven_s": np.r_[0.0, np.cumsum(steps)], "plan_prof": prof, "m": m})

    if not rows:
        raise SystemExit(f"no recorded runs in {args.dir}")
    groups = group_by_goal(data, args.goal_tol)
    for k, members in enumerate(groups):
        plot_goal(k, members, shown, extent, args, os.path.join(args.dir, f"goal_{k}.png"))
    goal_table(groups, args.dir)
    cols = list(rows[0])
    with open(os.path.join(args.dir, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()} for r in rows)
    print(f"{'run':<16} {'plan cl':>8} {'driven cl':>9} {'max dev':>8} {'mean dev':>8} {'goal err':>8} "
          f"{'plan L':>7} {'driven L':>8} {'time':>6}")
    for r in rows:
        print(f"{r['run']:<16} {r['plan_fp_clearance']:>8.3f} {r['driven_fp_clearance']:>9.3f} {r['max_dev']:>8.3f} "
              f"{r['mean_dev']:>8.3f} {r['goal_error']:>8.3f} {r['plan_length']:>7.2f} {r['driven_length']:>8.2f} "
              f"{r['duration']:>6.1f}")
    print(f"(metres / seconds; figures and summary.csv in {args.dir})")


if __name__ == "__main__":
    main()
