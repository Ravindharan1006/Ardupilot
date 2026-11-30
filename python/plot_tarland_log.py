#!/usr/bin/env python3
"""
Plot drone and target trajectories from a TarLand HITL CSV log.

Usage:
    python plot_tarland_log.py /path/to/tarland_hitl_YYYYMMDD_HHMMSS.csv
    python plot_tarland_log.py log.csv --save trajectory.png
    python plot_tarland_log.py log.csv --save trajectory.png --no-show
"""

import argparse
import csv
import os
import sys

import matplotlib.pyplot as plt

REQUIRED_COLUMNS = ("drone_north_m", "drone_east_m", "target_north_m", "target_east_m")


def load_trajectories(csv_path):
    """Return (drone_east, drone_north, target_east, target_north) lists.

    Only rows that carry all four position fields are used, i.e. the
    TARGET_UPDATE_AND_DRONE_SNAPSHOT rows. Event-only rows are skipped.
    """
    drone_e, drone_n, target_e, target_n = [], [], [], []

    with open(csv_path, newline="") as f:
        reader = csv.DictReader(f)

        missing = [c for c in REQUIRED_COLUMNS if c not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f"CSV is missing columns: {', '.join(missing)}")

        for row in reader:
            values = [row.get(c, "").strip() for c in REQUIRED_COLUMNS]
            if not all(values):
                continue
            try:
                dn, de, tn, te = (float(v) for v in values)
            except ValueError:
                continue

            drone_n.append(dn)
            drone_e.append(de)
            target_n.append(tn)
            target_e.append(te)

    return drone_e, drone_n, target_e, target_n


def plot_trajectories(drone_e, drone_n, target_e, target_n, title):
    fig = plt.figure(figsize=(10, 10))

    plt.plot(drone_e, drone_n, "b", linewidth=2, label="Drone")
    plt.plot(target_e, target_n, "r", linewidth=2, label="Target")

    plt.scatter(drone_e[0], drone_n[0], color="blue", marker="o", s=80, label="Drone Start")
    plt.scatter(target_e[0], target_n[0], color="red", marker="o", s=80, label="Target Start")
    plt.scatter(drone_e[-1], drone_n[-1], color="blue", marker="x", s=100, label="Drone End")
    plt.scatter(target_e[-1], target_n[-1], color="red", marker="x", s=100, label="Target End")

    plt.xlabel("East (m)")
    plt.ylabel("North (m)")
    plt.title(title)
    plt.grid(True)
    plt.legend()
    plt.axis("equal")

    return fig


def main():
    parser = argparse.ArgumentParser(description="Plot trajectories from a TarLand HITL CSV log.")
    parser.add_argument("csv_path", help="Path to the tarland_hitl_*.csv log file")
    parser.add_argument("--save", metavar="PATH", help="Save the figure to this path (e.g. plot.png)")
    parser.add_argument("--no-show", action="store_true", help="Do not open an interactive window")
    args = parser.parse_args()

    if not os.path.isfile(args.csv_path):
        sys.exit(f"File not found: {args.csv_path}")

    drone_e, drone_n, target_e, target_n = load_trajectories(args.csv_path)

    if not drone_n:
        sys.exit("No trajectory rows found in the log (tracking loop may not have run).")

    print(f"Loaded {len(drone_n)} trajectory samples from {args.csv_path}")

    title = f"Drone and Target Trajectories\n{os.path.basename(args.csv_path)}"
    fig = plot_trajectories(drone_e, drone_n, target_e, target_n, title)

    if args.save:
        fig.savefig(args.save, dpi=150, bbox_inches="tight")
        print(f"Figure saved: {os.path.abspath(args.save)}")

    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
