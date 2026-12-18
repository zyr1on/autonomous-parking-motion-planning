"""X5: the four project blocks appear verbatim in README and in the report source."""
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
BLOCKS = [b for b in (ROOT / "docs" / "proje_tanimi.md").read_text(encoding="utf-8").strip().split("\n\n")]


def test_blocks_are_the_four_required_ones():
    heads = [b.split(":")[0] for b in BLOCKS]
    assert heads == ["Project AREA", "PROJECT / CASE STUDY TITLE", "CASE STUDY", "EXPECTED WORKING SIMILATION",
                     "THEORECTIAL REPORT"]


@pytest.mark.parametrize("block", BLOCKS)
def test_readme_contains_block(block):
    assert block in (ROOT / "README.md").read_text(encoding="utf-8")


def test_report_contains_blocks():
    md = ROOT / "docs" / "report" / "teorik_rapor.md"
    if not md.exists():
        pytest.skip("report not built yet")
    txt = md.read_text(encoding="utf-8")
    assert all(b in txt for b in BLOCKS)
