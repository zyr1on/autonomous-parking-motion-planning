"""Verify DOIs in references/sources.yaml against Crossref and store the
returned metadata (references/crossref_cache.json). Run:

    python -m autopark.report.refcheck
"""
from __future__ import annotations

import json
import time
import urllib.parse
import urllib.request
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
REF = ROOT / "references"
UA = "autopark-reference-check/0.1 (python urllib)"


def fetch(doi: str) -> dict | None:
    url = "https://api.crossref.org/works/" + urllib.parse.quote(doi)
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    try:
        with urllib.request.urlopen(req, timeout=30) as r:
            return json.loads(r.read().decode("utf-8"))["message"]
    except Exception as exc:  # network or 404
        return {"_error": str(exc)}


def summarise(m: dict) -> dict:
    if "_error" in m:
        return {"ok": False, "error": m["_error"]}
    year = None
    for k in ("published-print", "published", "issued", "published-online"):
        if m.get(k, {}).get("date-parts"):
            year = m[k]["date-parts"][0][0]
            break
    return {
        "ok": True,
        "title": (m.get("title") or [""])[0],
        "authors": [f"{a.get('given', '')} {a.get('family', '')}".strip() for a in m.get("author", [])],
        "editors": [f"{a.get('given', '')} {a.get('family', '')}".strip() for a in m.get("editor", [])],
        "year": year,
        "container": (m.get("container-title") or [""])[0],
        "volume": m.get("volume"), "issue": m.get("issue"), "page": m.get("page"),
        "type": m.get("type"), "publisher": m.get("publisher"),
        "url": m.get("URL"), "isbn": m.get("ISBN"),
    }


def main():
    src = yaml.safe_load((REF / "sources.yaml").read_text(encoding="utf-8"))
    cache_f = REF / "crossref_cache.json"
    cache = json.loads(cache_f.read_text(encoding="utf-8")) if cache_f.exists() else {}
    for e in src:
        doi = e.get("doi")
        if not doi or (doi in cache and cache[doi].get("ok")):
            continue
        cache[doi] = summarise(fetch(doi))
        time.sleep(0.3)
        s = cache[doi]
        print(f"{e['key']:32s} {'OK ' if s.get('ok') else 'ERR'} {s.get('year')} {s.get('title', s.get('error'))[:90]}")
    cache_f.write_text(json.dumps(cache, indent=1, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
