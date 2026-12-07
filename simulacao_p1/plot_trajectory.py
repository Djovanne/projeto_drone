#!/usr/bin/env python3
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt

# P02 vertices and T01 tolerances, the same values drone_sim.py checks.
VERTICES = {"A": (0.0, 0.0), "B": (1.5, 0.0), "C": (1.5, 1.5), "D": (0.0, 1.5)}
ALTITUDE_M, ALTITUDE_TOL_M, POSITION_TOL_M = 1.8, 0.10, 0.30


def load_csv(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    if not rows:
        raise SystemExit(f"No trajectory rows found in {path}")

    def column(name):
        try:
            return [float(row[name]) for row in rows]
        except (KeyError, ValueError) as exc:
            raise SystemExit(f"CSV is missing a valid '{name}' column") from exc

    return {
        "time": column("sim_time_s"),
        "x": column("x_m"),
        "y": column("y_m"),
        "z": column("z_m"),
        "event": [row.get("event", "") for row in rows],
    }


def main():
    parser = argparse.ArgumentParser(description="Plot a drone simulation CSV trajectory.")
    parser.add_argument("csv_file", nargs="?", default="flight_log.csv")
    parser.add_argument("--save", default="trajectory.png",
                        help="Output image filename (default: trajectory.png)")
    args = parser.parse_args()

    path = Path(args.csv_file)
    if not path.is_file():
        raise SystemExit(f"CSV file not found: {path}")

    data = load_csv(path)
    t, x, y, z = data["time"], data["x"], data["y"], data["z"]
    resets = [i for i, event in enumerate(data["event"]) if "reset" in event or "boundary" in event]

    fig = plt.figure(figsize=(14, 5))
    fig.suptitle(f"Drone trajectory - {path.name}")

    # 3D view, with points colored by simulation time.
    ax3d = fig.add_subplot(1, 3, 1, projection="3d")
    points = ax3d.scatter(x, y, z, c=t, cmap="viridis", s=8)
    ax3d.plot(x, y, z, color="gray", linewidth=0.8, alpha=0.7)
    ax3d.scatter(x[0], y[0], z[0], color="green", s=55, label="Start")
    ax3d.scatter(x[-1], y[-1], z[-1], color="red", marker="X", s=55, label="End")
    ax3d.set(xlabel="X (m)", ylabel="Y (m)", zlabel="Height (m)", title="3D trajectory")
    ax3d.legend()
    fig.colorbar(points, ax=ax3d, label="Simulation time (s)", shrink=0.7, pad=0.2)

    # Top-down view, against the P02 square and the vertex tolerance.
    ax_xy = fig.add_subplot(1, 3, 2)
    square = list(VERTICES.values()) + [VERTICES["A"]]
    ax_xy.plot(*zip(*square), "k--", linewidth=0.8, label="P02 square")
    for name, (vx, vy) in VERTICES.items():
        ax_xy.add_patch(plt.Circle((vx, vy), POSITION_TOL_M, fill=False, color="gray", linestyle=":"))
        ax_xy.annotate(name, (vx, vy), textcoords="offset points", xytext=(8, 8))
    ax_xy.plot(x, y, color="steelblue", linewidth=1.5)
    ax_xy.scatter(x[0], y[0], color="green", s=55, label="Start")
    ax_xy.scatter(x[-1], y[-1], color="red", marker="X", s=55, label="End")
    if resets:
        ax_xy.scatter([x[i] for i in resets], [y[i] for i in resets], color="red", marker="x", s=45,
                      label="Hold reset / failsafe")
    ax_xy.set(xlabel="X (m)", ylabel="Y (m)", title="Top-down path")
    ax_xy.set_aspect("equal", adjustable="datalim")
    ax_xy.grid(True, alpha=0.3)
    ax_xy.legend(fontsize=8)

    # Altitude profile, against the T01 band.
    ax_z = fig.add_subplot(1, 3, 3)
    ax_z.axhspan(ALTITUDE_M - ALTITUDE_TOL_M, ALTITUDE_M + ALTITUDE_TOL_M, color="green", alpha=0.12,
                 label="1.80 m +/- 0.10 m")
    ax_z.plot(t, z, color="darkorange")
    ax_z.set(xlabel="Simulation time (s)", ylabel="Height (m)", title="Altitude over time")
    ax_z.grid(True, alpha=0.3)
    ax_z.legend(fontsize=8, loc="lower center")

    fig.tight_layout()
    fig.savefig(args.save, dpi=160, bbox_inches="tight")
    print(f"Saved plot to {args.save}")
    plt.show()


if __name__ == "__main__":
    main()
