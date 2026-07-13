import sys
from pathlib import Path


WS_ROOT = Path(__file__).resolve().parents[4]
SCRIPTS = WS_ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))


def test_critical_bags_are_always_kept():
    from inventory_rosbags import classify_bag

    decision = classify_bag(
        "20260710_A5_adaptive_6_preflight_v9_cone10_150s",
        has_metadata=True,
        required_topics=True,
        referenced=False,
    )

    assert decision[0] == "critical"
    assert decision[1] == "keep"


def test_report_reference_overrides_incomplete_candidate():
    from inventory_rosbags import classify_bag

    decision = classify_bag(
        "old_failed_run",
        has_metadata=False,
        required_topics=False,
        referenced=True,
    )

    assert decision[1] == "keep"
    assert "referenced" in decision[2]


def test_unreferenced_incomplete_bag_is_delete_candidate():
    from inventory_rosbags import classify_bag

    decision = classify_bag(
        "temporary_smoke",
        has_metadata=False,
        required_topics=False,
        referenced=False,
    )

    assert decision[0] == "incomplete"
    assert decision[1] == "delete_candidate"
