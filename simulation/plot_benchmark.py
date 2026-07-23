#!/usr/bin/env python3
"""Plot trajectory and speed panels from a benchmark result directory."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml


COLORS = {
    "battle_fast2": "#d62728",
    "slash_marc": "#1f77b4",
    "slash_marc_joint": "#2ca02c",
}
LABELS = {
    "battle_fast2": "battle_fast2",
    "slash_marc": "Slash-MARC sequential",
    "slash_marc_joint": "Slash-MARC joint",
}


def load_rows(path):
    with Path(path).open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    numeric = {
        "seed",
        "time_s",
        "x_m",
        "y_m",
        "measured_speed_mps",
        "applied_speed_mps",
    }
    for row in rows:
        for key in numeric:
            row[key] = float(row[key])
    return rows


def load_reference(metadata):
    path = Path(metadata["reference_path"])
    reference_format = metadata.get("reference_format")
    if reference_format == "example_waypoints" or (
        reference_format is None and metadata["track"] == "example"
    ):
        data = np.loadtxt(str(path), delimiter=";", skiprows=3)
        return data[:-1, 1:3]
    data = np.loadtxt(str(path), delimiter=",", comments="#")
    return data[:, :2]


def load_map(metadata):
    yaml_path = Path(metadata["map_yaml"])
    with yaml_path.open("r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    image_path = yaml_path.parent / config["image"]
    # ROS map YAML anchors the image at the lower-left world origin, whereas
    # image row zero is the top row.  Flip once so ``origin="lower"`` below
    # uses the same world-to-pixel convention as map_server/F1TENTH Gym.
    image = np.flipud(np.asarray(Image.open(str(image_path)).convert("L")))
    resolution = float(config["resolution"])
    origin = [float(value) for value in config["origin"][:2]]
    extent = [
        origin[0],
        origin[0] + image.shape[1] * resolution,
        origin[1],
        origin[1] + image.shape[0] * resolution,
    ]
    return image, extent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_dir")
    parser.add_argument("--output", default="comparison.png")
    parser.add_argument("--seed", type=int)
    args = parser.parse_args()
    result_dir = Path(args.result_dir).resolve()
    payload = json.loads((result_dir / "results.json").read_text(encoding="utf-8"))
    metadata = payload["metadata"]
    rows = load_rows(result_dir / "traces.csv")
    reference = load_reference(metadata)
    map_image, map_extent = load_map(metadata)

    scenarios = sorted({row["scenario"] for row in rows})
    controllers = [
        name
        for name in ("battle_fast2", "slash_marc", "slash_marc_joint")
        if any(row["controller"] == name for row in rows)
    ]
    available_seeds = sorted({int(row["seed"]) for row in rows})
    seed = available_seeds[0] if args.seed is None else int(args.seed)
    if seed not in available_seeds:
        raise SystemExit(
            "seed %d not present; available: %s" %
            (seed, ",".join(str(value) for value in available_seeds))
        )
    figure, axes = plt.subplots(
        2,
        len(scenarios),
        # A one-scenario lap plot still needs room for the four-entry legend.
        figsize=(max(7.2, 5.2 * len(scenarios)), 8.0),
        squeeze=False,
        gridspec_kw={"height_ratios": [1.35, 0.65]},
    )

    for column, scenario in enumerate(scenarios):
        trajectory_axis = axes[0, column]
        speed_axis = axes[1, column]
        selected = [
            row
            for row in rows
            if row["scenario"] == scenario and int(row["seed"]) == seed
        ]
        all_x = [row["x_m"] for row in selected]
        all_y = [row["y_m"] for row in selected]
        if metadata.get("stop_on_lap", False):
            all_x.extend(reference[:, 0].tolist())
            all_y.extend(reference[:, 1].tolist())
        margin = 2.5
        bounds = (
            min(all_x) - margin,
            max(all_x) + margin,
            min(all_y) - margin,
            max(all_y) + margin,
        )
        trajectory_axis.imshow(
            map_image,
            cmap="gray",
            origin="lower",
            extent=map_extent,
            vmin=0,
            vmax=255,
            alpha=0.55,
        )
        trajectory_axis.plot(
            reference[:, 0],
            reference[:, 1],
            linestyle="--",
            color="#666666",
            linewidth=1.0,
            alpha=0.8,
            label="reference",
        )
        for controller in controllers:
            group = [row for row in selected if row["controller"] == controller]
            if not group:
                continue
            trajectory_axis.plot(
                [row["x_m"] for row in group],
                [row["y_m"] for row in group],
                color=COLORS[controller],
                linewidth=2.0,
                label=LABELS[controller],
            )
            trajectory_axis.scatter(
                group[0]["x_m"],
                group[0]["y_m"],
                color=COLORS[controller],
                marker="o",
                s=28,
                zorder=5,
            )
            speed_axis.plot(
                [row["time_s"] for row in group],
                [row["measured_speed_mps"] for row in group],
                color=COLORS[controller],
                linewidth=1.8,
                label=LABELS[controller],
            )
        trajectory_axis.set_xlim(bounds[0], bounds[1])
        trajectory_axis.set_ylim(bounds[2], bounds[3])
        trajectory_axis.set_aspect("equal", adjustable="box")
        trajectory_axis.set_title("%s, seed %d" % (scenario, seed))
        trajectory_axis.set_xlabel("x [m]")
        trajectory_axis.set_ylabel("y [m]")
        trajectory_axis.grid(alpha=0.2)
        speed_axis.set_xlabel("simulation time [s]")
        speed_axis.set_ylabel("measured speed [m/s]")
        speed_axis.set_ylim(bottom=-0.03)
        speed_axis.grid(alpha=0.25)

    handles, labels = axes[0, 0].get_legend_handles_labels()
    figure.legend(
        handles,
        labels,
        loc="upper center",
        bbox_to_anchor=(0.5, 0.965),
        ncol=len(labels),
    )
    envelope = (
        "native Battle envelope"
        if metadata.get("battle_speed_cap_mps") is None else
        "common %.2f m/s envelope" % metadata["battle_speed_cap_mps"]
    )
    figure.suptitle(
        "Three-controller closed-loop comparison (%s, %s)"
        % (metadata["track"], envelope),
        y=0.995,
    )
    figure.tight_layout(rect=(0.0, 0.0, 1.0, 0.92))
    output_path = result_dir / args.output
    figure.savefig(str(output_path), dpi=170, bbox_inches="tight")
    print(output_path)


if __name__ == "__main__":
    main()
