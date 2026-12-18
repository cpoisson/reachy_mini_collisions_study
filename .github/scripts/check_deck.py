"""Check that the deck works under a sub-path (GitHub Pages serves it at /<repo>/).

Fails on a root-absolute URL ("/assets/...") in the HTML, JS or CSS, and on a local file the deck
references that is missing from the site directory or lies outside it: HTML src/href, CSS url(), JS
module imports, the JSON data the JS fetches, and the "file" entries of the data under assets/ (the
STL meshes).

    python .github/scripts/check_deck.py [site_dir]     # default: presentation
"""

import json
import re
import sys
from pathlib import Path

site = Path(sys.argv[1] if len(sys.argv) > 1 else "presentation")
errors = []

ABSOLUTE = re.compile(
    r"""(?:\b(?:src|href)\s*=\s*["']|\burl\(\s*["']?|\b(?:fetch|import)\(\s*[`"']|\bfrom\s*["']|^\s*import\s*["'])/(?!/)"""
)
IMPORT = re.compile(r"""(?:\bfrom\s*|^\s*import\s*|\bimport\(\s*)["'](\.{1,2}/[^"']+)["']""", re.M)
ROOT = site.resolve()
for path in sorted(p for ext in ("html", "js", "css") for p in site.rglob(f"*.{ext}")):
    if "tools" in path.relative_to(site).parts:
        continue
    for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        if ABSOLUTE.search(line):
            errors.append(f"{path}:{n}: root-absolute URL breaks under a sub-path: {line.strip()[:120]}")


def need(ref: str, base: Path, origin: str) -> None:
    ref = ref.split("#")[0].split("?")[0]
    if not ref or re.match(r"^[a-z]+:|^//|^data:", ref) or "${" in ref:
        return
    target = (base / ref).resolve()
    if not target.is_relative_to(ROOT):
        errors.append(f"{origin}: {ref} is outside the site")
    elif not target.is_file():
        errors.append(f"{origin}: missing {ref}")


index = site / "index.html"
html = index.read_text(encoding="utf-8")
for ref in re.findall(r"""\b(?:src|href)\s*=\s*["']([^"']+)["']""", html):
    need(ref, site, "index.html")
for css in site.rglob("*.css"):
    for ref in re.findall(r"""url\(\s*["']?([^"')]+)["']?\s*\)""", css.read_text(encoding="utf-8")):
        if not ref.startswith("#"):
            need(ref, css.parent, str(css.relative_to(site)))

for js in site.rglob("*.js"):
    if "tools" not in js.relative_to(site).parts:
        for ref in IMPORT.findall(js.read_text(encoding="utf-8")):
            need(ref, js.parent, str(js.relative_to(site)))

main_js = (site / "assets/js/main.js").read_text(encoding="utf-8")
m = re.search(r"const files\s*=\s*\[([^\]]*)\]", main_js)
data_files = re.findall(r"""["']([\w-]+)["']""", m.group(1)) if m else [p.stem for p in (site / "assets/data").glob("*.json")]
if not data_files:
    errors.append("assets/js/main.js: no data file list found")


def walk(node, origin):
    if isinstance(node, dict):
        for k, v in node.items():
            if k == "file" and isinstance(v, str) and v.startswith("assets/"):
                need(v, site, origin)
            else:
                walk(v, origin)
    elif isinstance(node, list):
        for v in node:
            walk(v, origin)


for name in data_files:
    path = site / "assets/data" / f"{name}.json"
    if not path.is_file():
        errors.append(f"assets/js/main.js: missing assets/data/{name}.json")
        continue
    walk(json.loads(path.read_text(encoding="utf-8")), f"assets/data/{name}.json")

for e in errors:
    print(e)
print(f"deck check: {len(data_files)} data files, {'FAILED' if errors else 'ok'} ({len(errors)} errors)")
sys.exit(1 if errors else 0)
