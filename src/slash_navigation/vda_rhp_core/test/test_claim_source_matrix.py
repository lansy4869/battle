from pathlib import Path


import csv
import yaml


ROOT = Path(__file__).resolve().parents[4]
SOURCES = ROOT / "docs/research/vda_rhp/sources.yaml"
MATRIX = ROOT / "docs/research/vda_rhp/claim_source_matrix.csv"


def test_claim_matrix_has_sources_locators_and_required_rows():
    source_ids = {item["source_id"] for item in yaml.safe_load(SOURCES.read_text())["sources"]}
    with MATRIX.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert {"B12", "B24", "B25", "C1", "C2", "C3"} <= {
        row["claim_id"] for row in rows
    }
    assert all(row["source_id"] in source_ids for row in rows)
    assert all(row["locator"] for row in rows)
    assert {row["status"] for row in rows} <= {
        "CONFIRMED_FULL_TEXT", "CONFIRMED_PUBLIC", "PROVISIONAL"
    }


def test_missing_2025_full_text_keeps_novelty_gate_closed():
    sources = yaml.safe_load(SOURCES.read_text())["sources"]
    paper = next(item for item in sources if item["source_id"] == "KUSUMA_KIM_2025")
    boundary = (ROOT / "docs/research/vda_rhp/innovation_boundary.md").read_text()
    if paper["access_level"] != "FULL_TEXT":
        assert "NOVELTY_GATE: CLOSED" in boundary
        assert "Functional reproduction" in boundary
    else:
        assert len(paper["local_sha256"]) == 64
        assert int(paper["page_count"]) > 0
        assert paper["retrieved_at"]
        assert "NOVELTY_GATE: OPEN" in boundary
        assert "REVIEWER:" in boundary
        assert "APPROVED_AT:" in boundary
        for claim_id in ("C1", "C2", "C3"):
            assert "{} OVERLAP_DECISION:".format(claim_id) in boundary
