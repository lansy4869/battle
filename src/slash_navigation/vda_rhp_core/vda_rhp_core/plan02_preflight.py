"""Fail-closed machine-readable gate for the Plan-02 functional baseline."""

from collections.abc import Mapping
from dataclasses import dataclass
import hashlib
import os
from pathlib import Path
import re
import sqlite3
import stat
import subprocess
from typing import Tuple

import osqp
import yaml


PROTECTED_SOURCE_PATHS = (
    "src/slash_navigation/roboracer_china_2025/battle_fast2_node.py",
    "src/slash_navigation/roboracer_china_2025/launch/battle_fast2.launch.py",
    "src/slash_navigation/roboracer_china_2025/launch/global_mpc_battle_arbiter.launch.py",
    "src/slash_navigation/roboracer_china_2025/roboracer_china_2025/battle_fast2_node.py",
    "src/slash_navigation/roboracer_china_2025/roboracer_china_2025/adaptive_speed_scheduler.py",
    "src/slash_navigation/roboracer_china_2025/roboracer_china_2025/advisor_candidate_scoring.py",
    "src/slash_navigation/roboracer_china_2025/roboracer_china_2025/drive_arbiter_core.py",
    "src/slash_navigation/roboracer_china_2025/roboracer_china_2025/drive_arbiter_node.py",
    "src/slash_navigation/roboracer_china_2025/roboracer_china_2025/global_raceline_advisor.py",
    "src/slash_navigation/roboracer_china_2025/roboracer_china_2025/"
    "global_raceline_advisor_node.py",
    "src/slash_navigation/roboracer_china_2025/roboracer_china_2025/local_racing_line.py",
    "src/slash_navigation/roboracer_china_2025/roboracer_china_2025/"
    "raceline_guided_local_planner.py",
    "src/slash_navigation/roboracer_china_2025/roboracer_china_2025/reachability_core.py",
)

REQUIRED_VEHICLE_SURFACES = (
    "gym_params",
    "planner_config",
    "base_to_laser_tf",
    "scan_origin",
    "clearance_evaluator",
)

_TOP_LEVEL_KEYS = frozenset(
    {
        "schema_version",
        "observed_utc",
        "foundation_commit",
        "evidence",
        "dependencies",
        "vehicle_contract_artifact_sha256",
        "vehicle_surfaces",
        "protected_sources",
        "tests",
        "foundation_case_verdict",
        "plan02_preflight_verdict",
    }
)
_HEX_40 = re.compile(r"^[0-9a-f]{40}$")
_HEX_64 = re.compile(r"^[0-9a-f]{64}$")
_UTC_TIMESTAMP = re.compile(
    r"^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}(?:\.\d+)?Z$"
)


@dataclass(frozen=True)
class Plan02Preflight:
    observed_utc: str
    foundation_commit: str
    vehicle_contract_artifact_sha256: str
    protected_sources: Tuple[Tuple[str, str], ...]
    passed_tests: int


def _regular_file(path: Path, description: str) -> Path:
    try:
        metadata = os.lstat(str(path))
    except OSError as error:
        raise ValueError("{} is not a readable regular file".format(description)) from error
    if stat.S_ISLNK(metadata.st_mode) or not stat.S_ISREG(metadata.st_mode):
        raise ValueError("{} must be a regular file".format(description))
    return path


def _mapping(value, description: str) -> Mapping:
    if not isinstance(value, Mapping):
        raise ValueError("{} must be a mapping".format(description))
    return value


def _exact_keys(mapping: Mapping, expected, description: str) -> None:
    if frozenset(mapping) != frozenset(expected):
        raise ValueError("{} have unexpected or missing fields".format(description))


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        while True:
            block = stream.read(1024 * 1024)
            if not block:
                break
            digest.update(block)
    return digest.hexdigest()


def _validate_review_markers(repository_root: Path, evidence: Mapping) -> None:
    boundary_path = _regular_file(
        repository_root / "docs/research/vda_rhp/innovation_boundary.md",
        "innovation boundary",
    )
    boundary = boundary_path.read_text(encoding="utf-8")
    if boundary.count("NOVELTY_GATE: OPEN") != 1:
        raise ValueError("NOVELTY_GATE: OPEN must occur exactly once")
    if boundary.count("FULL_TEXT_REVIEW: COMPLETE") != 1:
        raise ValueError("FULL_TEXT_REVIEW: COMPLETE must occur exactly once")
    _exact_keys(
        evidence,
        ("novelty_gate", "full_text_review", "reproduction_fidelity"),
        "preflight evidence keys",
    )
    expected = {
        "novelty_gate": "OPEN",
        "full_text_review": "COMPLETE",
        "reproduction_fidelity": "FUNCTIONAL_FULLTEXT_INFORMED",
    }
    if dict(evidence) != expected:
        raise ValueError("preflight evidence markers do not match the review")


def _validate_dependencies(dependencies: Mapping) -> None:
    _exact_keys(dependencies, ("osqp", "sqlite3"), "dependency keys")
    if dependencies["osqp"] != osqp.__version__:
        raise ValueError("Plan 02 OSQP version does not match the runtime")
    if dependencies["sqlite3"] != sqlite3.sqlite_version:
        raise ValueError("Plan 02 SQLite version does not match the runtime")


def _validate_protected_sources(
    repository_root: Path, records
) -> Tuple[Tuple[str, str], ...]:
    if not isinstance(records, list) or len(records) != len(PROTECTED_SOURCE_PATHS):
        raise ValueError("Plan 02 protected sources must contain exactly 13 records")
    normalized = []
    for record in records:
        record = _mapping(record, "protected source record")
        _exact_keys(record, ("path", "sha256"), "protected source record keys")
        path_value = record["path"]
        digest = record["sha256"]
        if not isinstance(path_value, str) or not isinstance(digest, str):
            raise ValueError("protected source path and hash must be strings")
        if not _HEX_64.fullmatch(digest):
            raise ValueError("protected source hash must be 64 lowercase hex digits")
        normalized.append((path_value, digest))

    paths = tuple(path for path, _ in normalized)
    if paths != PROTECTED_SOURCE_PATHS or len(set(paths)) != len(paths):
        raise ValueError("Plan 02 protected sources are missing, duplicated, or reordered")
    for relative_path, expected_digest in normalized:
        path = _regular_file(
            repository_root / relative_path,
            "protected source {}".format(relative_path),
        )
        if _sha256(path) != expected_digest:
            raise ValueError(
                "protected source hash changed: {}".format(relative_path)
            )
    return tuple(normalized)


def _validate_git_commit(repository_root: Path, commit: str) -> None:
    git_marker = repository_root / ".git"
    if not git_marker.exists():
        return
    completed = subprocess.run(
        [
            "git",
            "-C",
            str(repository_root),
            "cat-file",
            "-e",
            "{}^{{commit}}".format(commit),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    if completed.returncode != 0:
        raise ValueError("foundation commit is not present in this repository")


def validate_plan02_preflight(
    preflight_path, repository_root
) -> Plan02Preflight:
    """Validate all local evidence required before claiming a Plan-02 baseline."""

    path = _regular_file(Path(preflight_path), "Plan 02 preflight")
    root = Path(repository_root).resolve()
    if not root.is_dir():
        raise ValueError("repository root must be a directory")
    try:
        path.resolve().relative_to(root)
    except ValueError as error:
        raise ValueError("Plan 02 preflight must be inside the repository") from error

    try:
        payload = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise ValueError("Plan 02 preflight YAML is unreadable") from error
    payload = _mapping(payload, "Plan 02 preflight")
    if frozenset(payload) != _TOP_LEVEL_KEYS:
        raise ValueError("Plan 02 preflight top-level keys are incomplete or unknown")
    if payload["schema_version"] != 1:
        raise ValueError("Plan 02 preflight schema_version must be 1")
    if payload["plan02_preflight_verdict"] != "PASS":
        raise ValueError("Plan 02 preflight verdict is not PASS")

    observed_utc = payload["observed_utc"]
    if not isinstance(observed_utc, str) or not _UTC_TIMESTAMP.fullmatch(observed_utc):
        raise ValueError("Plan 02 observed_utc must be an ISO-8601 UTC timestamp")
    foundation_commit = payload["foundation_commit"]
    if not isinstance(foundation_commit, str) or not _HEX_40.fullmatch(
        foundation_commit
    ):
        raise ValueError("foundation commit must be 40 lowercase hex digits")
    _validate_git_commit(root, foundation_commit)

    _validate_review_markers(root, _mapping(payload["evidence"], "evidence"))
    _validate_dependencies(
        _mapping(payload["dependencies"], "dependencies")
    )

    vehicle_digest = payload["vehicle_contract_artifact_sha256"]
    if not isinstance(vehicle_digest, str) or not _HEX_64.fullmatch(vehicle_digest):
        raise ValueError("vehicle contract artifact hash is malformed")
    if payload["vehicle_surfaces"] != list(REQUIRED_VEHICLE_SURFACES):
        raise ValueError("Plan 02 vehicle surfaces are incomplete or reordered")

    protected = _validate_protected_sources(root, payload["protected_sources"])
    tests = _mapping(payload["tests"], "tests")
    _exact_keys(tests, ("passed", "failed"), "tests keys")
    passed = tests["passed"]
    failed = tests["failed"]
    if (
        isinstance(passed, bool)
        or not isinstance(passed, int)
        or passed <= 0
        or isinstance(failed, bool)
        or not isinstance(failed, int)
        or failed != 0
    ):
        raise ValueError("Plan 02 tests must record positive passed and zero failed")
    if payload["foundation_case_verdict"] != "PASS":
        raise ValueError("Plan 02 foundation case verdict is not PASS")

    return Plan02Preflight(
        observed_utc=observed_utc,
        foundation_commit=foundation_commit,
        vehicle_contract_artifact_sha256=vehicle_digest,
        protected_sources=protected,
        passed_tests=passed,
    )


__all__ = (
    "PROTECTED_SOURCE_PATHS",
    "REQUIRED_VEHICLE_SURFACES",
    "Plan02Preflight",
    "validate_plan02_preflight",
)
