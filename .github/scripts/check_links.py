"""Check the relative links of the docs and the deck: every target exists, every #anchor into a markdown file names
one of its headings. External links (http, mailto) are not fetched.

    python3 .github/scripts/check_links.py          # from the repository root; exit 1 on a broken link

Covers every tracked *.md file and the deck's HTML (presentation/index.html). Links inside code blocks and inline
code are ignored.
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parents[2]
MD_LINK = re.compile(r"!?\[[^\]]*\]\(\s*<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\s*\)")
MD_REF = re.compile(r"^\s*\[(?!\^)[^\]]+\]:\s*(\S+)", re.M)  # not footnotes
HTML_LINK = re.compile(r"\b(?:href|src)\s*=\s*\"([^\"]+)\"")
FENCE = re.compile(r"^(```|~~~).*?^\1", re.M | re.S)
INLINE = re.compile(r"`[^`\n]*`")


def slug(heading: str) -> str:
    """GitHub's anchor for a heading."""
    h = re.sub(r"<[^>]+>", "", heading).strip().lower()
    h = re.sub(r"[^\w\- ]", "", h)
    return h.replace(" ", "-")


def anchors(md: Path) -> set[str]:
    text = FENCE.sub("", md.read_text(encoding="utf-8"))
    seen: dict[str, int] = {}
    out = set()
    for m in re.finditer(r"^#{1,6}\s+(.*?)\s*#*\s*$", text, re.M):
        s = slug(m.group(1))
        n = seen.get(s, 0)
        out.add(s if n == 0 else f"{s}-{n}")
        seen[s] = n + 1
    out |= set(re.findall(r"<a\s+(?:name|id)=\"([^\"]+)\"", text))
    return out


def targets(path: Path):
    text = path.read_text(encoding="utf-8")
    if path.suffix == ".md":
        text = INLINE.sub("", FENCE.sub("", text))
        yield from MD_LINK.findall(text)
        yield from MD_REF.findall(text)
    else:
        yield from HTML_LINK.findall(text)


def check(path: Path) -> list[str]:
    bad = []
    for t in targets(path):
        if re.match(r"^[a-z][a-z0-9+.-]*:", t, re.I) or t.startswith("//") or "{" in t or "$" in t:
            continue  # external, or a template in the deck's scripts
        ref, _, anchor = t.partition("#")
        ref = unquote(ref)
        dest = path if not ref else (ROOT / ref.lstrip("/") if ref.startswith("/") else path.parent / ref)
        if not dest.exists():
            bad.append(f"{path.relative_to(ROOT)}: {t} (no such file)")
        elif anchor and dest.suffix == ".md" and dest.is_file() and anchor not in anchors(dest):
            bad.append(f"{path.relative_to(ROOT)}: {t} (no heading #{anchor})")
    return bad


def main() -> int:
    files = subprocess.run(["git", "ls-files", "--cached", "--others", "--exclude-standard", "*.md", "presentation/*.html"], cwd=ROOT, capture_output=True,
                           text=True, check=True).stdout.split()
    files = sorted({f for f in files if (ROOT / f).is_file()})
    bad = [b for f in files for b in check(ROOT / f)]
    for b in bad:
        print(b)
    print(f"{len(files)} files checked, {len(bad)} broken link(s)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
