#!/usr/bin/env python3
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


WORKSPACE = Path(__file__).resolve().parent
CSV_DIR = WORKSPACE / "src" / "sim_wayp_plan_tools" / "csv"
OUTPUT = WORKSPACE / "results" / "custom_tracks_preview.png"
COLUMNS = ["x", "y", "z", "yaw", "mps", "change_flag"]
ROUTES = {
    "Easy": CSV_DIR / "custom_easy_track.csv",
    "Medium": CSV_DIR / "custom_medium_track.csv",
    "Hard": CSV_DIR / "custom_hard_track.csv",
}


def distance(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def orientation(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (
        b[1] - a[1]
    ) * (c[0] - a[0])


def proper_intersection(a, b, c, d):
    first = orientation(a, b, c) * orientation(a, b, d)
    second = orientation(c, d, a) * orientation(c, d, b)
    return first < -1.0e-10 and second < -1.0e-10


def self_intersections(points):
    crossings = []
    count = len(points)
    for first in range(count):
        a = points[first]
        b = points[(first + 1) % count]
        for second in range(first + 2, count):
            if first == 0 and second == count - 1:
                continue
            c = points[second]
            d = points[(second + 1) % count]
            if proper_intersection(a, b, c, d):
                crossings.append((first, second))
    return crossings


def minimum_radius(points):
    radii = []
    count = len(points)
    for index, middle in enumerate(points):
        before = points[(index - 1) % count]
        after = points[(index + 1) % count]
        twice_area = abs(orientation(before, middle, after))
        if twice_area < 1.0e-8:
            continue
        radius = (
            distance(before, middle)
            * distance(middle, after)
            * distance(after, before)
            / (2.0 * twice_area)
        )
        radii.append(radius)
    return min(radii) if radii else math.inf


def load_and_check(path):
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != COLUMNS:
            raise ValueError(f"{path.name}: expected columns {COLUMNS}")
        rows = list(reader)

    if len(rows) < 20:
        raise ValueError(f"{path.name}: too few waypoints")

    for row_number, row in enumerate(rows, start=2):
        try:
            values = [float(row[column]) for column in COLUMNS]
        except (TypeError, ValueError) as error:
            raise ValueError(f"{path.name}:{row_number}: invalid number") from error
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"{path.name}:{row_number}: non-finite value")

    points = [(float(row["x"]), float(row["y"])) for row in rows]
    if distance(points[0], (0.0, 2.0)) > 0.05:
        raise ValueError(f"{path.name}: start is incompatible with vehicle spawn")

    closed_points = points + [points[0]]
    gaps = [distance(a, b) for a, b in zip(closed_points, closed_points[1:])]
    if max(gaps) > 0.65:
        raise ValueError(f"{path.name}: waypoint gap exceeds 0.65 m")
    if gaps[-1] >= 4.0:
        raise ValueError(f"{path.name}: path will not be detected as a closed loop")

    crossings = self_intersections(points)
    if crossings:
        raise ValueError(f"{path.name}: self-intersections at {crossings[:3]}")

    radius = minimum_radius(points)
    if radius < 1.8:
        raise ValueError(f"{path.name}: estimated radius {radius:.2f} m is infeasible")

    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    if min(xs) < -20.0 or max(xs) > 40.0 or min(ys) < -6.0 or max(ys) > 20.0:
        raise ValueError(f"{path.name}: route exceeds the intended visible area")

    length = sum(gaps)
    return points, length, radius, max(gaps)


def main():
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(figsize=(12, 6.5))

    for label, path in ROUTES.items():
        points, length, radius, max_gap = load_and_check(path)
        xs = [point[0] for point in points] + [points[0][0]]
        ys = [point[1] for point in points] + [points[0][1]]
        axes.plot(xs, ys, linewidth=2.0, label=f"{label} ({length:.1f} m)")
        axes.scatter(points[0][0], points[0][1], marker="o", s=45)
        print(
            f"{label}: {len(points)} waypoints, length={length:.2f} m, "
            f"min_radius={radius:.2f} m, max_gap={max_gap:.3f} m"
        )

    axes.annotate("Shared start (0, 2)", xy=(0.0, 2.0), xytext=(1.5, 0.0))
    axes.set_title("Custom Controller-Comparison Waypoint Routes")
    axes.set_xlabel("x [m]")
    axes.set_ylabel("y [m]")
    axes.set_aspect("equal", adjustable="box")
    axes.grid(True, alpha=0.3)
    axes.legend()
    figure.tight_layout()
    figure.savefig(OUTPUT, dpi=180)
    plt.close(figure)
    print(f"Saved preview: {OUTPUT}")


if __name__ == "__main__":
    main()
