#!/usr/bin/env python3
"""Inventory rosbag2 directories and emit conservative cleanup decisions."""

import argparse
import csv
import os
import sqlite3
import subprocess
from datetime import datetime, timezone
from pathlib import Path

import yaml


CRITICAL_NAMES = {
    "20260708_141021_A5_original_battle_fast2_5mps_5laps",
    "20260708_H_F5_iter_012_P1_delta_gain_base5_150s",
    "20260710_A5_adaptive_6_preflight_v9_cone10_150s",
}
KEEP_KEYWORDS = ("baseline", "frozen", "best", "accepted", "5laps")
REQUIRED_TOPICS = {"/odom", "/drive"}


def classify_bag(name, has_metadata, required_topics, referenced):
    lower = str(name).lower()
    if name in CRITICAL_NAMES or any(keyword in lower for keyword in KEEP_KEYWORDS):
        return "critical", "keep", "critical baseline/frozen/best/accepted asset"
    if referenced:
        return "referenced", "keep", "referenced by report, result, script, or documentation"
    if not has_metadata or not required_topics:
        return "incomplete", "delete_candidate", "unreferenced incomplete bag or missing control topics"
    if lower.startswith("r5_mincurv_"):
        return "r5", "keep", "current R5 experiment"
    return "complete", "archive_candidate", "complete but currently unreferenced experiment"


def directory_size(path):
    if path.is_file():
        return int(path.stat().st_size)
    return int(sum(item.stat().st_size for item in path.rglob("*") if item.is_file()))


def metadata_details(path):
    metadata_path = path / "metadata.yaml"
    db3_files = sorted(path.glob("*.db3")) if path.is_dir() else []
    topics = set()
    duration_s = 0.0
    metadata_ok = False
    if metadata_path.is_file():
        try:
            info = yaml.safe_load(metadata_path.read_text())
            bag = info.get("rosbag2_bagfile_information", {})
            duration_s = float(bag.get("duration", {}).get("nanoseconds", 0)) * 1e-9
            for item in bag.get("topics_with_message_count", []):
                name = item.get("topic_metadata", {}).get("name", "")
                if name:
                    topics.add(name)
            metadata_ok = True
        except (OSError, TypeError, ValueError, yaml.YAMLError):
            metadata_ok = False
    if not topics and db3_files:
        try:
            with sqlite3.connect(f"file:{db3_files[0]}?mode=ro", uri=True) as connection:
                topics = {row[0] for row in connection.execute("SELECT name FROM topics")}
        except sqlite3.Error:
            pass
    return metadata_ok, db3_files, topics, duration_s


def is_referenced(name, workspace):
    roots = [workspace / "validation_outputs", workspace / "results", workspace / "scripts"]
    roots.extend(workspace.glob("*.md"))
    existing = [str(path) for path in roots if path.exists()]
    if not existing:
        return False
    command = ["rg", "-l", "--fixed-strings", "--glob", "!bags_inventory.csv", name, *existing]
    result = subprocess.run(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return result.returncode == 0


def build_inventory(workspace):
    bags_root = workspace / "bags"
    rows = []
    for path in sorted(bags_root.iterdir(), key=lambda item: item.name):
        has_metadata, db3_files, topics, duration_s = metadata_details(path)
        referenced = is_referenced(path.name, workspace)
        has_required = REQUIRED_TOPICS.issubset(topics) and (
            "/scan" in topics or "/scan_racing" in topics
        )
        category, decision, reason = classify_bag(
            path.name,
            has_metadata=has_metadata,
            required_topics=has_required,
            referenced=referenced,
        )
        stat = path.stat()
        rows.append(
            {
                "bag_path": str(path.relative_to(workspace)),
                "size_bytes": directory_size(path),
                "created_time": datetime.fromtimestamp(
                    stat.st_mtime, tz=timezone.utc
                ).astimezone().isoformat(),
                "has_metadata": int(has_metadata),
                "db3_count": len(db3_files),
                "topic_count": len(topics),
                "duration_s": f"{duration_s:.6f}",
                "referenced_by_report": int(referenced),
                "category": category,
                "decision": decision,
                "reason": reason,
            }
        )
    return rows


def write_outputs(rows, output_dir):
    output_dir.mkdir(parents=True, exist_ok=True)
    inventory = output_dir / "bags_inventory.csv"
    with inventory.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()) if rows else [])
        if rows:
            writer.writeheader()
            writer.writerows(rows)

    mapping = {
        "delete_candidate": output_dir / "bags_cleanup_candidates.txt",
        "keep": output_dir / "bags_keep_list.txt",
        "archive_candidate": output_dir / "bags_archive_candidates.txt",
    }
    for decision, path in mapping.items():
        selected = [row for row in rows if row["decision"] == decision]
        lines = [
            f"{row['size_bytes']}\t{row['bag_path']}\t{row['reason']}"
            for row in selected
        ]
        path.write_text("\n".join(lines) + ("\n" if lines else ""))

    delete_rows = [row for row in rows if row["decision"] == "delete_candidate"]
    archive_rows = [row for row in rows if row["decision"] == "archive_candidate"]
    keep_rows = [row for row in rows if row["decision"] == "keep"]
    print(f"delete_candidates={len(delete_rows)}")
    print(f"archive_candidates={len(archive_rows)}")
    print(f"keep={len(keep_rows)}")
    print(f"estimated_delete_bytes={sum(row['size_bytes'] for row in delete_rows)}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--workspace", default=str(Path(__file__).resolve().parents[1]))
    parser.add_argument("--output", default="results/bag_cleanup")
    args = parser.parse_args()
    workspace = Path(args.workspace).resolve()
    output = Path(args.output)
    if not output.is_absolute():
        output = workspace / output
    rows = build_inventory(workspace)
    write_outputs(rows, output)


if __name__ == "__main__":
    main()
