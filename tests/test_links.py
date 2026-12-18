"""Every relative link and image in the Markdown documents points to an existing file.

Also usable as a script: ``python tests/test_links.py`` prints the broken links.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path
from urllib.parse import unquote

import pytest

ROOT = Path(__file__).resolve().parents[1]
DOCS = [ROOT / "README.md", *sorted((ROOT / "docs").glob("*.md")), *sorted((ROOT / "references").glob("*.md")),
        *sorted((ROOT / "results").rglob("*.md")), ROOT / "cv" / "cv.md"]
LINK = re.compile(r"!?\[[^\]]*\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")


def _anchor_slug(heading: str) -> str:
    """GitHub heading anchor: lower case, punctuation dropped, spaces -> '-'."""
    s = heading.strip().lower()
    s = re.sub(r"[^\w\- ]", "", s, flags=re.UNICODE)
    return s.replace(" ", "-")


def broken_links(md: Path) -> list[str]:
    text = md.read_text(encoding="utf-8")
    # ignore fenced code blocks
    text_nc = re.sub(r"```.*?```", "", text, flags=re.S)
    anchors = {_anchor_slug(h) for h in re.findall(r"^#+\s+(.*)$", text, flags=re.M)}
    bad = []
    for target in LINK.findall(text_nc):
        if re.match(r"^[a-z]+:", target):          # http:, https:, mailto:
            continue
        path, _, frag = target.partition("#")
        if not path:
            if frag and frag not in anchors:
                bad.append(target)
            continue
        if not (md.parent / unquote(path)).exists():
            bad.append(target)
    return bad


@pytest.mark.parametrize("md", [d for d in DOCS if d.exists()], ids=lambda p: str(p.relative_to(ROOT)))
def test_relative_links_resolve(md):
    assert broken_links(md) == []


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    n = 0
    for d in DOCS:
        if d.exists():
            for b in broken_links(d):
                n += 1
                print(f"{d.relative_to(ROOT)}: {b}")
    print(f"{n} broken link(s)")
    sys.exit(1 if n else 0)
