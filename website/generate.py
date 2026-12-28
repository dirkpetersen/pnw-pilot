#!/usr/bin/env python3
"""Make the feature pages of the website from PNW-PORT-0113-FEATURES.md (the only source). Python stdlib only.

It stops with an error when the text does not have the form it expects, or when a count does not agree with the counts in the
source. So an entry can never be missing on the site without a red build.
"""
import re
import sys
import tomllib
from collections import Counter
from html import escape
from pathlib import Path

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / "PNW-PORT-0113-FEATURES.md"
OUT = HERE / "docs" / "list"
SNIPPETS = HERE / "snippets" / "generated"

STATES = {  # state in the source: (text on the site, explanation)
  "ported": ("In 0.11.3", "our code is there and does the same as before"),
  "changed": ("Changed in 0.11.3", "it is there, but works differently or is new"),
  "upstream": ("From the base", "openpilot 0.11.3 or xnor has it by itself"),
  "pending": ("Being ported", "not in this version yet"),
  "dropped": ("Dropped", "not brought to 0.11.3"),
  "retired": ("Retired", "removed or replaced before 0.11.3"),
}
GONE = ("dropped", "retired")
CARS = {"Lightning": "F-150 Lightning", "Raven": "Tesla Model S", "both cars": "Both cars", "device": "Device"}
CAR_KEY = {"Lightning": "lightning", "Raven": "tesla", "both cars": "both", "device": "device"}
# in the source, but not on the site (owner, 2026-12-28): the driver monitoring group, and the entries about it in other groups
HIDDEN_GROUPS = ("Driver monitoring",)
HIDDEN_NUMBERS = ("2", "3", "4", "169", "233", "326", "459")
LABEL = re.compile(r"\s*\*(Note|Rows?|Other settings):\*\s*")


class SourceError(Exception):
  pass


def need(ok, message):
  if not ok:
    raise SourceError(message)


def slug(name):
  return re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-")


def section(text, title):
  m = re.search(rf"^## {re.escape(title)}\n(.*?)(?=^## |\Z)", text, re.M | re.S)
  need(m, f"no section '## {title}'")
  return m.group(1)


def table(text, header):
  """The rows of the table whose header line starts with this."""
  lines = text.split("\n")
  at = [i for i, line in enumerate(lines) if line.startswith(header)]
  need(len(at) == 1, f"{len(at)} tables start with '{header}', not 1")
  rows = []
  for line in lines[at[0] + 2:]:
    if not line.startswith("|"):
      break
    rows.append([c.strip() for c in line.strip().strip("|").split("|")])
  need(rows, f"the table '{header}' is empty")
  width = lines[at[0]].count("|") - 1
  # strip("|") also eats empty cells at the end of a row
  return [r + [""] * (width - len(r)) for r in rows]


def blocks(text):
  """(heading the entry stands under, first line, other lines) of each '- ' entry."""
  heading, out = None, []
  for line in text.split("\n"):
    if line.startswith("#"):
      heading = line.lstrip("#").strip()
    elif line.startswith("- "):
      out.append((heading, line[2:].strip(), []))
    elif line.startswith("  ") and out:
      out[-1][2].append(line.strip())
  return out


def parse(text):
  counts = table(section(text, "States and numbers"), "| State |")
  want_state = {r[0]: int(r[1]) for r in counts}
  total = want_state.pop("all")
  need(set(want_state) == set(STATES), f"states of the source: {sorted(want_state)}")
  groups = {r[0]: int(r[1]) for r in table(section(text, "States and numbers"), "| Group |")}

  dated = {}
  for day, first, rest in blocks(section(text, "View 1: by date")):
    m = re.match(r"\*\*F(\d+) ", first)
    need(m and re.fullmatch(r"\d{4}-\d\d-\d\d", day or "") and rest, f"view 1, entry not understood: {first[:90]}")
    need(m[1] not in dated, f"F{m[1]} is in view 1 twice")
    dated[m[1]] = (day, rest[-1])

  entries, seen = [], set()
  for group, first, rest in blocks(section(text, "View 2: by group")):
    m = re.fullmatch(r'<a id="f(\d+)"></a>\*\*F(\d+) (.+)\*\* \((\w+), ([\w ]+)\)', first)
    need(m and m[1] == m[2] and len(rest) == 2, f"view 2, entry not understood: {first[:90]}")
    number, name, state, car = m[1], m[3], m[4], m[5]
    need(state in STATES and car in CARS, f"F{number}: state '{state}' or car '{car}' is not known")
    need(number in dated and number not in seen, f"F{number} is not in view 1, or it is in view 2 twice")
    seen.add(number)
    parts = LABEL.split(rest[0])
    entries.append({"n": number, "name": name, "state": state, "car": car, "group": group, "text": parts[0],
                    "extra": list(zip(parts[1::2], parts[2::2], strict=True)), "first": dated[number][0], "proof": dated[number][1]})

  need(len(entries) == total and seen == set(dated), f"the source says {total} entries, found {len(entries)} by group and {len(dated)} by date")
  found = Counter(e["group"] for e in entries)
  need(found == Counter(groups), f"entries by group {dict(found)}, but the source says {groups}")
  states = Counter(e["state"] for e in entries)
  need(all(states[s] == n for s, n in want_state.items()), f"entries by state {dict(states)}, but the source says {want_state}")

  settings = table(section(text, "All settings rows"), "| Row | Page |")
  m = re.search(r"^- Settings rows:.*?\(([^)]*)\)", text, re.M)
  need(m, "no line '- Settings rows:'")
  want = {k: int(v) for k, v in re.findall(r"([A-Z][a-z]+|small screen) (\d+)", m[1])}
  pages = Counter(r[1] for r in settings)
  # ">=": the source says 39 rows for the small screen, its own table has 41
  need(set(pages) == set(want) and all(pages[p] >= n for p, n in want.items()), f"settings rows {dict(pages)}, but the source says {want}")
  return entries, list(groups), settings


def hidden(entries, groups):
  """The numbers of all entries that are not on the site."""
  numbers = {e["n"] for e in entries}
  wrong = (set(HIDDEN_GROUPS) - set(groups)) | (set(HIDDEN_NUMBERS) - numbers)
  need(not wrong, f"hidden, but not in the source: {sorted(wrong)}")
  return {e["n"] for e in entries if e["group"] in HIDDEN_GROUPS or e["n"] in HIDDEN_NUMBERS}


def inline(text, links):
  """The little Markdown of the source as HTML: `code`, [text](#anchor) and *emphasis*. A link to a hidden entry (None) becomes text."""
  out = []
  for i, part in enumerate(text.split("`")):
    if i % 2:
      out.append(f"<code>{escape(part)}</code>")
      continue
    part = re.sub(r"\b(k?m)/s([23])\b", lambda m: f"{m[1]}/s{chr(0xb0 + int(m[2]))}", escape(part, quote=False))
    part = re.sub(r"\[([^\]]+)\]\(#([\w-]+)\)", lambda m: f'<a href="{to}">{m[1]}</a>' if (to := links(m[2])) else m[1], part)
    out.append(part)
  need(len(out) % 2, f"a ` is not closed: {text[:90]}")
  return "".join(out)


def chips(e):
  return (f'<span class="chip chip-{CAR_KEY[e["car"]]}">{CARS[e["car"]]}</span>' +
          f'<span class="chip chip-state chip-{e["state"]}">{STATES[e["state"]][0]}</span>')


def entry_html(e, level, links):
  name = re.sub(r"([*_`<>\[\]])", r"\\\1", e["name"])
  out = [f'{"#" * level} {name} {{ #f{e["n"]} }}\n', f'<div class="entry"><p class="chips">{chips(e)}</p>', f'<p>{inline(e["text"], links)}</p>']
  proof = [f"<p>First commit {e['first']}. {inline(e['proof'], links)}</p>"]
  for label, value in e["extra"]:
    if label == "Other settings":
      proof.insert(0, f"<p>Other settings: {inline(value, links)}</p>")
    elif label == "Note":
      out.append(f'<p class="note">{inline(value, links)}</p>')
    else:
      out.append(f'<p class="setting"><span>Settings</span> {inline(value, links)}</p>')
  out.append(f'<details><summary>Dates, commits and code (F{e["n"]})</summary>{"".join(proof)}</details></div>\n')
  return "\n".join(out)


def build(entries, groups, settings):
  """All generated files: name below docs/list or snippets/generated -> text."""
  hide = hidden(entries, groups)
  entries, groups = [e for e in entries if e["n"] not in hide], [g for g in groups if g not in HIDDEN_GROUPS]
  group_of = {e["n"]: slug(e["group"]) for e in entries}

  def links(base):
    def link(anchor):
      if anchor == "all-settings-rows":
        return base + "../settings.md"
      if anchor[1:] in hide:
        return None
      need(anchor[1:] in group_of, f"link to #{anchor}, which does not exist")
      return f"{base}{group_of[anchor[1:]]}.md#{anchor}"
    return link

  pages, snippets = {}, {}
  for g in groups:
    mine = [e for e in entries if e["group"] == g]
    now, gone = [e for e in mine if e["state"] not in GONE], [e for e in mine if e["state"] in GONE]
    text = [f"# {g}\n", f'<p class="lead">{len(now)} features in this version{f", {len(gone)} that are gone" if gone else ""}. ' +
            '<a href="index.md">All groups, with a filter</a></p>\n']
    text += [entry_html(e, 2, links("")) for e in now]
    if gone:
      text += ["## Retired and dropped { #gone }\n"] + [entry_html(e, 3, links("")) for e in gone]
    pages[f"{slug(g)}.md"] = "\n".join(text)

  # one list with a filter; the search has the group pages, so this one and the timeline stay out of it
  rows = []
  for e in entries:
    rows.append(f'<li data-car="{CAR_KEY[e["car"]]}" data-group="{slug(e["group"])}" data-state="{e["state"]}">' +
                f'<a href="{group_of[e["n"]]}.md#f{e["n"]}">{escape(e["name"])}</a> {chips(e)}<p>{inline(e["text"], links(""))}</p></li>')
  options = "".join(f'<option value="{slug(g)}">{escape(g)}</option>' for g in groups)
  states = "".join(f'<option value="{s}">{t}: {why}</option>' for s, (t, why) in STATES.items())
  snippets["features.html"] = (
    '<div class="filter" data-filter="feature-list" hidden>\n' +
    '<label>Text<input type="search" name="text" placeholder="for example: charger" autocomplete="off"></label>\n' +
    '<label>Car<select name="car"><option value="">All</option><option value="lightning">F-150 Lightning</option>' +
    '<option value="tesla">Tesla Model S</option></select></label>\n' +
    f'<label>Group<select name="group"><option value="">All groups</option>{options}</select></label>\n' +
    f'<label>State<select name="state"><option value="">All states</option>{states}</select></label>\n' +
    f'<p class="count" role="status">{len(entries)} entries</p>\n</div>\n' +
    '<ul class="feature-list" id="feature-list">\n' + "\n".join(rows) + "\n</ul>\n")
  snippets["groups.html"] = '<ul class="group-list">\n' + "\n".join(
    f'<li><a href="{slug(g)}.md">{escape(g)}</a> <span>{sum(e["group"] == g for e in entries)}</span></li>' for g in groups) + "\n</ul>\n"
  snippets["states.html"] = '<dl class="states">\n' + "\n".join(
    f'<dt><span class="chip chip-state chip-{s}">{t}</span></dt><dd>{sum(e["state"] == s for e in entries)} entries: {why}</dd>'
    for s, (t, why) in STATES.items()) + "\n</dl>\n"

  text, month = [], None
  names = "January February March April May June July August September October November December".split()
  for day in sorted({e["first"] for e in entries}):
    if day[:7] != month:
      month = day[:7]
      text.append(f"## {names[int(month[5:]) - 1]} {month[:4]}\n")
    items = "".join(f'<li><a href="{group_of[e["n"]]}.md#f{e["n"]}">{escape(e["name"])}</a> {chips(e)}</li>\n' for e in entries if e["first"] == day)
    text.append(f'<div class="day"><p><time datetime="{day}">{int(day[8:])} {names[int(day[5:7]) - 1][:3]}</time></p><ul>\n{items}</ul></div>\n')
  snippets["timeline.md"] = "\n".join(text)

  title = {e["n"]: e["name"] for e in entries}
  text = []
  order = ["Toggles", "Network", "Software", "Device", "Developer", "small screen"]
  need({r[1] for r in settings} == set(order), "a settings page is new or missing")
  for page in order:
    head = "Small screen of the comma 4" if page == "small screen" else f"{page} page"
    rows = []
    for row, _, param, default, car, refs in (r for r in settings if r[1] == page):
      refs = re.findall(r"\(#(f\d+)\)", refs)
      if refs and all(a[1:] in hide for a in refs):
        continue
      feats = ", ".join(f'<a href="{links("list/")(a)}">{escape(title[a[1:]])}</a>' for a in refs if a[1:] not in hide)
      need(feats and car in CARS, f"settings row not understood: {row}")
      rows.append(f'<tr><th scope="row">{escape(row)}</th><td>{escape(default)}</td><td>{CARS[car]}</td>' +
                  f'<td>{inline(param, links("list/"))}</td><td>{feats}</td></tr>')
    text.append(f'## {head}\n\n<div class="wide" tabindex="0" role="region" aria-label="{head}"><table class="settings"><thead><tr><th>Row</th>' +
                '<th>Default</th><th>Car</th><th>Parameter</th><th>Feature</th></tr></thead><tbody>\n' + "\n".join(rows) + "\n</tbody></table></div>\n")
  snippets["settings.md"] = "\n".join(text)
  return pages, snippets


def check_nav(pages, toml):
  """Each group page must be in the menu, and the menu must not name a group that is gone."""
  menu = set(re.findall(r'"list/([\w-]+\.md)"', str(tomllib.loads(toml)["project"]["nav"]).replace("'", '"')))
  hand = {"index.md", "timeline.md"}
  need(menu - hand == set(pages), f"nav in zensical.toml and the groups differ: {sorted((menu - hand) ^ set(pages))}")


def main():
  entries, groups, settings = parse(SOURCE.read_text(encoding="utf-8"))
  pages, snippets = build(entries, groups, settings)
  check_nav(pages, (HERE / "zensical.toml").read_text(encoding="utf-8"))
  for folder, files in ((OUT, pages), (SNIPPETS, snippets)):
    folder.mkdir(parents=True, exist_ok=True)
    for old in folder.iterdir():
      if old.name not in ("index.md", "timeline.md") and old.name not in files:
        old.unlink()
    for name, text in files.items():
      (folder / name).write_text(text, encoding="utf-8")
  written = sum(len(re.findall(r"^##+ .*\{ #f\d+ \}$", (OUT / p).read_text(encoding="utf-8"), re.M)) for p in pages)
  hide = len(hidden(entries, groups))
  need(written + hide == len(entries), f"wrote {written} entries and hid {hide}, but the source has {len(entries)}")
  rows = snippets["settings.md"].count('<th scope="row">')
  print(f"wrote {written} entries on {len(pages)} group pages, {hide} are hidden, and {rows} of {len(settings)} settings rows")


if __name__ == "__main__":
  try:
    main()
  except SourceError as e:
    sys.exit(f"generate.py: {e}")
