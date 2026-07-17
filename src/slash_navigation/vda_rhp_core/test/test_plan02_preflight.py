import hashlib
import sqlite3

import osqp
import pytest
import yaml

from vda_rhp_core.plan02_preflight import (
    PROTECTED_SOURCE_PATHS,
    REQUIRED_VEHICLE_SURFACES,
    validate_plan02_preflight,
)


def _sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _write_fixture(tmp_path, **overrides):
    root = tmp_path / "repo"
    preflight_path = root / "docs/research/vda_rhp/plan02_preflight.yaml"
    preflight_path.parent.mkdir(parents=True)
    boundary_path = root / "docs/research/vda_rhp/innovation_boundary.md"
    boundary_path.write_text(
        "NOVELTY_GATE: OPEN\nFULL_TEXT_REVIEW: COMPLETE\n",
        encoding="utf-8",
    )

    protected = []
    for index, relative_path in enumerate(PROTECTED_SOURCE_PATHS):
        path = root / relative_path
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("protected {}\n".format(index), encoding="utf-8")
        protected.append(
            {"path": relative_path, "sha256": _sha256(path)}
        )

    payload = {
        "schema_version": 1,
        "observed_utc": "2026-07-15T12:00:00Z",
        "foundation_commit": "a" * 40,
        "evidence": {
            "novelty_gate": "OPEN",
            "full_text_review": "COMPLETE",
            "reproduction_fidelity": "FUNCTIONAL_FULLTEXT_INFORMED",
        },
        "dependencies": {
            "osqp": osqp.__version__,
            "sqlite3": sqlite3.sqlite_version,
        },
        "vehicle_contract_artifact_sha256": "b" * 64,
        "vehicle_surfaces": list(REQUIRED_VEHICLE_SURFACES),
        "protected_sources": protected,
        "tests": {"passed": 930, "failed": 0},
        "foundation_case_verdict": "PASS",
        "plan02_preflight_verdict": "PASS",
    }
    for key, value in overrides.items():
        payload[key] = value
    preflight_path.write_text(yaml.safe_dump(payload), encoding="utf-8")
    return root, preflight_path, payload


def test_complete_machine_readable_preflight_passes(tmp_path):
    root, path, _ = _write_fixture(tmp_path)

    result = validate_plan02_preflight(path, root)

    assert result.foundation_commit == "a" * 40
    assert result.passed_tests == 930
    assert len(result.protected_sources) == 13


def test_non_pass_verdict_fails_closed(tmp_path):
    root, path, _ = _write_fixture(
        tmp_path, plan02_preflight_verdict="FAIL"
    )
    with pytest.raises(ValueError, match="Plan 02 preflight verdict"):
        validate_plan02_preflight(path, root)


@pytest.mark.parametrize(
    "key,value,error",
    (
        ("schema_version", 2, "schema"),
        ("foundation_commit", "bad", "commit"),
        ("vehicle_contract_artifact_sha256", "bad", "vehicle"),
        ("foundation_case_verdict", "FAIL", "foundation case"),
        ("tests", {"passed": 930, "failed": 1}, "tests"),
    ),
)
def test_malformed_or_failed_gate_fields_are_rejected(
    tmp_path, key, value, error
):
    root, path, _ = _write_fixture(tmp_path, **{key: value})
    with pytest.raises(ValueError, match=error):
        validate_plan02_preflight(path, root)


def test_dependency_versions_must_match_runtime(tmp_path):
    root, path, _ = _write_fixture(
        tmp_path,
        dependencies={"osqp": "9.9.9", "sqlite3": sqlite3.sqlite_version},
    )
    with pytest.raises(ValueError, match="OSQP"):
        validate_plan02_preflight(path, root)


def test_vehicle_surfaces_are_exact_and_ordered(tmp_path):
    root, path, _ = _write_fixture(
        tmp_path,
        vehicle_surfaces=list(reversed(REQUIRED_VEHICLE_SURFACES)),
    )
    with pytest.raises(ValueError, match="vehicle surfaces"):
        validate_plan02_preflight(path, root)


def test_every_protected_path_is_required_once(tmp_path):
    root, path, payload = _write_fixture(tmp_path)
    payload["protected_sources"][-1] = dict(
        payload["protected_sources"][0]
    )
    path.write_text(yaml.safe_dump(payload), encoding="utf-8")

    with pytest.raises(ValueError, match="protected sources"):
        validate_plan02_preflight(path, root)


def test_current_protected_source_mutation_is_rejected(tmp_path):
    root, path, _ = _write_fixture(tmp_path)
    (root / PROTECTED_SOURCE_PATHS[3]).write_text(
        "mutated\n", encoding="utf-8"
    )

    with pytest.raises(ValueError, match="protected source hash"):
        validate_plan02_preflight(path, root)


@pytest.mark.parametrize(
    "boundary,error",
    (
        ("FULL_TEXT_REVIEW: COMPLETE\n", "NOVELTY_GATE"),
        ("NOVELTY_GATE: OPEN\n", "FULL_TEXT_REVIEW"),
        (
            "NOVELTY_GATE: OPEN\nNOVELTY_GATE: OPEN\n"
            "FULL_TEXT_REVIEW: COMPLETE\n",
            "NOVELTY_GATE",
        ),
    ),
)
def test_repository_review_markers_are_bound(tmp_path, boundary, error):
    root, path, _ = _write_fixture(tmp_path)
    (root / "docs/research/vda_rhp/innovation_boundary.md").write_text(
        boundary, encoding="utf-8"
    )

    with pytest.raises(ValueError, match=error):
        validate_plan02_preflight(path, root)


def test_unknown_or_missing_top_level_key_is_rejected(tmp_path):
    root, path, payload = _write_fixture(tmp_path)
    payload["unexpected"] = True
    path.write_text(yaml.safe_dump(payload), encoding="utf-8")
    with pytest.raises(ValueError, match="top-level keys"):
        validate_plan02_preflight(path, root)

    del payload["unexpected"]
    del payload["observed_utc"]
    path.write_text(yaml.safe_dump(payload), encoding="utf-8")
    with pytest.raises(ValueError, match="top-level keys"):
        validate_plan02_preflight(path, root)


def test_preflight_and_protected_sources_must_be_regular_files(tmp_path):
    root, path, _ = _write_fixture(tmp_path)
    target = tmp_path / "preflight-target.yaml"
    path.replace(target)
    path.symlink_to(target)
    with pytest.raises(ValueError, match="regular file"):
        validate_plan02_preflight(path, root)
