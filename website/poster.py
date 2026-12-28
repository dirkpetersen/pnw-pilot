#!/usr/bin/env python3
"""Put the pictures of the curve database page together as one SVG file for sharing, in the light colours. Python stdlib only.

usage: poster.py <output file>
"""
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PANELS = (("map", 0, 0), ("olympia", 1, 0), ("portland", 2, 0), ("passes", 0, 1), ("many", 1, 1), ("totals", 2, 1))
W, GAP, TOP, ROW = 360, 20, 110, 540


def poster():
  css = (HERE / "docs/css/pnw.css").read_text(encoding="utf-8")
  light = re.search(r'\[data-md-color-scheme="default"\] \{(.*?)\}', css, re.S)[1]
  colours = dict(re.findall(r"--(\w+): (#\w+);", light)) | {"display": re.search(r"--display: ([^;]+);", css)[1]}
  rules = re.search(r"/\* ---- curve database pictures.*?\*/\n(.*?)\n/\* ----", css, re.S)[1]
  rules = re.sub(r"var\(--(\w+)\)", lambda m: colours[m[1]], rules)
  body = ""
  for name, col, row in PANELS:
    svg = (HERE / f"snippets/curve-db/{name}.html").read_text(encoding="utf-8")
    height = re.search(r'viewBox="0 0 360 (\d+)"', svg)[1]
    body += svg.replace("<svg ", f'<svg x="{GAP + col * (W + GAP)}" y="{TOP + row * ROW}" width="{W}" height="{height}" ', 1)
  width, height = GAP + 3 * (W + GAP), TOP + 2 * ROW + 40
  title = "Curves, learned by driving them"
  return f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}" role="img" aria-labelledby="poster-title">
<title id="poster-title">{title}: the curve database of PNW Pilot, from real drives</title>
<style>{rules}</style>
<rect width="{width}" height="{height}" fill="{colours["paper"]}"/>
<g class="cd"><text class="cd-big" x="{GAP}" y="58">{title}</text>
<text x="{GAP}" y="88">The curve database of PNW Pilot, from real drives on Interstate 5. Not a speed recommendation: the posted limits apply.</text>
<text class="cd-m" x="{GAP}" y="{height - 16}">dirkpetersen.github.io/pnw-pilot. Coast and rivers: Natural Earth.</text></g>
{body}</svg>
'''


if __name__ == "__main__":
  out = Path(sys.argv[1])
  out.parent.mkdir(parents=True, exist_ok=True)
  out.write_text(poster(), encoding="utf-8")
