from pathlib import Path


import csv
import re
import yaml


ROOT = Path(__file__).resolve().parents[4]
SOURCES = ROOT / "docs/research/vda_rhp/sources.yaml"
MATRIX = ROOT / "docs/research/vda_rhp/claim_source_matrix.csv"
BOUNDARY = ROOT / "docs/research/vda_rhp/innovation_boundary.md"

APPROVED_SOURCE_IDS = {
    "SEZER_GOKASAN_2012",
    "EVANS_ET_AL_2024",
    "KUSUMA_KIM_2025",
    "NUMEROW_ET_AL_2024",
    "PICCININI_ET_AL_2024",
}
REQUIRED_SOURCE_KEYS = {
    "source_id",
    "citation",
    "doi",
    "url",
    "access_level",
    "retrieved_at",
    "local_sha256",
    "page_count",
}
EXPECTED_MATRIX_HEADER = [
    "claim_id",
    "component",
    "claim_text",
    "source_id",
    "locator",
    "evidence_type",
    "status",
    "baseline_or_novelty",
    "implementation_consequence",
]
REQUIRED_CLAIM_IDS = {"B12", "B24", "B25", "C1", "C2", "C3"}
CONTRIBUTION_IDS = {"C1", "C2", "C3"}
MANDATED_BOUNDARY_STATEMENTS = (
    "The 2025 method remains a Functional reproduction until its full paper, "
    "supplementary material, and discoverable author code have been reviewed.",
    "Exact reproduction is forbidden unless parameters and algorithms are "
    "source-verifiable.",
)


def test_sources_have_exact_approved_ids_and_required_metadata():
    document = yaml.safe_load(SOURCES.read_text())
    sources = document["sources"]

    assert document["retrieval_date"] == "2026-07-13"
    assert len(sources) == len(APPROVED_SOURCE_IDS)
    assert {item["source_id"] for item in sources} == APPROVED_SOURCE_IDS

    for item in sources:
        assert REQUIRED_SOURCE_KEYS <= item.keys()
        assert isinstance(item["citation"], str) and item["citation"].strip()
        assert isinstance(item["access_level"], str) and item["access_level"].strip()
        assert item["retrieved_at"] == "2026-07-13"
        assert any(
            isinstance(item[key], str) and item[key].strip()
            for key in ("doi", "url")
        )
        if item["access_level"] == "FULL_TEXT":
            sha256 = item["local_sha256"]
            assert isinstance(sha256, str)
            assert re.fullmatch(r"[0-9a-f]{64}", sha256) is not None
            assert int(sha256, 16) > 0
            assert type(item["page_count"]) is int
            assert item["page_count"] > 0

    paper = next(item for item in sources if item["source_id"] == "KUSUMA_KIM_2025")
    assert paper["access_level"] != "FULL_TEXT"
    assert paper["local_sha256"] is None
    assert paper["page_count"] is None


def test_claim_matrix_has_exact_header_sources_locators_and_required_rows():
    source_ids = {
        item["source_id"] for item in yaml.safe_load(SOURCES.read_text())["sources"]
    }
    with MATRIX.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        assert reader.fieldnames == EXPECTED_MATRIX_HEADER
        rows = list(reader)
    assert REQUIRED_CLAIM_IDS <= {row["claim_id"] for row in rows}
    assert all(row["source_id"] in source_ids for row in rows)
    assert all(row["locator"] for row in rows)
    assert {row["status"] for row in rows} <= {
        "CONFIRMED_FULL_TEXT", "CONFIRMED_PUBLIC", "PROVISIONAL"
    }


def test_closed_gate_keeps_all_contribution_rows_provisional():
    assert "NOVELTY_GATE: CLOSED" in BOUNDARY.read_text()
    with MATRIX.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    contribution_rows = [row for row in rows if row["claim_id"] in CONTRIBUTION_IDS]

    assert {row["claim_id"] for row in contribution_rows} == CONTRIBUTION_IDS
    assert all(row["status"] == "PROVISIONAL" for row in contribution_rows)


def test_missing_2025_full_text_enforces_closed_novelty_gate_contract():
    boundary = BOUNDARY.read_text()

    assert boundary.count("NOVELTY_GATE:") == 1
    assert boundary.count("NOVELTY_GATE: CLOSED") == 1
    assert "NOVELTY_GATE: OPEN" not in boundary
    for statement in MANDATED_BOUNDARY_STATEMENTS:
        assert statement in boundary
    assert "blocks Plans 02 and 03" in boundary
    assert "Plan 04 downstream blocked" in boundary
