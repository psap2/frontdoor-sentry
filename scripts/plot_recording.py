"""Plot a simulator recording: ground truth against noisy radar readings.
"""
import json
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

MAX_RANGE = 6.0   
HALF_FOV_DEG = 60.0  


def load(path):
    truth, radar = [], []
    with open(path) as f:
        for line in f:
            msg = json.loads(line)
            t = msg["t_us"] / 1e6
            rows = truth if msg["topic"] == "truth" else radar
            for target in msg["targets"]:
                rows.append((t, target))
    return truth, radar


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    path = Path(sys.argv[1])
    truth, radar = load(path)

    fig, (ax_map, ax_range) = plt.subplots(1, 2, figsize=(13, 6))

    angles = [math.radians(a) for a in range(-int(HALF_FOV_DEG), int(HALF_FOV_DEG) + 1)]
    wedge_x = [0.0] + [MAX_RANGE * math.sin(a) for a in angles] + [0.0]
    wedge_y = [0.0] + [MAX_RANGE * math.cos(a) for a in angles] + [0.0]
    ax_map.fill(wedge_x, wedge_y, color="tab:blue", alpha=0.07, label="radar field of view")
    ax_map.plot([t["x"] for _, t in truth], [t["y"] for _, t in truth],
                color="black", linewidth=1.5, label="truth")
    ax_map.plot([t["x"] for _, t in radar], [t["y"] for _, t in radar],
                ".", color="tab:blue", label="radar readings")
    ax_map.plot(0, 0, "s", color="tab:red", label="radar / door")
    ax_map.set_aspect("equal")
    ax_map.set_xlim(-6.5, 6.5)
    ax_map.set_ylim(-0.5, 6.5)
    ax_map.set_xlabel("x (m), right of the sensor")
    ax_map.set_ylabel("y (m), out from the door")
    ax_map.set_title("Top-down map")
    ax_map.legend(loc="upper right", fontsize=8)

    ax_range.plot([t for t, _ in truth], [math.hypot(g["x"], g["y"]) for _, g in truth],
                  color="black", linewidth=1.5, label="truth")
    ax_range.plot([t for t, _ in radar], [math.hypot(r["x"], r["y"]) for _, r in radar],
                  ".", color="tab:blue", label="radar readings")
    ax_range.set_xlabel("time (s)")
    ax_range.set_ylabel("distance from door (m)")
    ax_range.set_title("Distance over time")
    ax_range.legend(fontsize=8)

    fig.suptitle(path.name)
    fig.tight_layout()
    out = path.with_suffix(".png")
    fig.savefig(out, dpi=110)
    print(f"saved {out}")

    truth_at = {}
    for t, g in truth:
        truth_at.setdefault(t, []).append(g)
    errors = [
        math.hypot(r["x"] - truth_at[t][0]["x"], r["y"] - truth_at[t][0]["y"])
        for t, r in radar
        if len(truth_at.get(t, [])) == 1
    ]
    if errors:
        rmse = math.sqrt(sum(e * e for e in errors) / len(errors))
        print(f"radar position error (RMSE): {rmse:.3f} m over {len(errors)} readings")


if __name__ == "__main__":
    main()
