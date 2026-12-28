#!/usr/bin/env python3
"""Check the finished website: no private data, no broken link, all features there. Python stdlib only.

usage: check_site.py [site folder]
"""
import re
import sys
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit

import generate

BASE = "/pnw-pilot/"
TEXT = {".html", ".json", ".xml", ".txt", ".js", ".css", ".md", ".svg"}
PRIVATE = {
  "IP address": r"(?<![\d.])(?!127\.0\.0\.1(?!\d)|0\.0\.0\.0(?!\d))(?:(?:25[0-5]|2[0-4]\d|1?\d?\d)\.){3}(?:25[0-5]|2[0-4]\d|1?\d?\d)(?![\d.])",
  "VIN": r"1FT6|5YJS",
  "server or bucket": r"execute-api|amazonaws|s3://|cloudfront\.net|internetchen|comma-curvedb|comma-remote",
  "device id": r"2fd850c60cc5|eb1f2f7",
  "position": r"-?\d{1,3}\.\d{4,}[\"'\]\s,;/]{1,12}(?:l(?:at|on|ng)\w*[\"':\s]{1,5})?-?\d{1,3}\.\d{4,}",
  "e-mail address": r"[\w.+-]+@[\w-]+\.(?:com|org|net|edu|gov|de|io|dev)\b",
  "key": r"\bak_[a-z0-9]{6,}|AKIA[0-9A-Z]{12,}|tskey-|-----BEGIN",
  "private repository": r"comma-workdir",
}


def private_data(text):
  """[(what, the text)] of all private data in it. The numbers of drawings are not data."""
  text = re.sub(r"""\s(?:d|points|viewBox|transform)=(?:"[^"]*"|'[^']*'|[^\s>]+)""", "", text)
  return [(what, m[0]) for what, rule in PRIVATE.items() for m in re.finditer(rule, text, re.I if what != "key" else 0)]


class Page(HTMLParser):
  def __init__(self, text):
    super().__init__()
    self.ids, self.links = set(), []
    self.feed(text)

  def handle_starttag(self, tag, attrs):
    attrs = dict(attrs)
    if attrs.get("id"):
      self.ids.add(attrs["id"])
    for name in ("href", "src"):
      if attrs.get(name) and tag != "base":
        self.links.append(attrs[name])


def check(site):
  errors = []
  files = [p for p in site.rglob("*") if p.is_file()]
  for p in files:
    rel = p.relative_to(site).as_posix()
    # the programs and styles of the theme itself are not our text
    if p.suffix in TEXT and not rel.startswith("assets/"):
      errors += [f"{rel}: {what}: {found}" for what, found in private_data(p.read_text(encoding="utf-8"))]

  pages = {p: Page(p.read_text(encoding="utf-8")) for p in files if p.suffix == ".html"}
  if not pages:
    return [f"no page in {site}"]
  for p, page in pages.items():
    here = BASE + p.relative_to(site).as_posix().removesuffix("index.html")
    for link in page.links:
      url = urlsplit(link)
      if url.netloc and not link.startswith("https://dirkpetersen.github.io" + BASE):
        continue
      if url.scheme and url.scheme not in ("http", "https"):
        continue
      path = unquote(url.path)
      if not path.startswith("/"):
        path = "/" + "/".join(resolve(here, path))
      if not f"{path}/".startswith(BASE):
        errors.append(f"{here}: link outside of the site: {link}")
        continue
      target = site / f"{path.rstrip("/")}/".removeprefix(BASE)
      if target.is_dir():
        target = target / "index.html"
      if not target.is_file():
        errors.append(f"{here}: broken link: {link}")
      elif url.fragment and target in pages and unquote(url.fragment) not in pages[target].ids and url.fragment != "__top":
        errors.append(f"{here}: no such place on the page: {link}")

  entries, groups, _ = generate.parse(generate.SOURCE.read_text(encoding="utf-8"))
  found = [i for g in groups for p in [site / "list" / generate.slug(g) / "index.html"] if p in pages for i in pages[p].ids if re.fullmatch(r"f\d+", i)]
  hide = {"f" + n for n in generate.hidden(entries, groups)}
  if sorted(found) != sorted({"f" + e["n"] for e in entries} - hide):
    errors.append(f"{len(found)} features on the pages of the groups, but {len(entries)} in the source and {len(hide)} of them hidden")
  errors += hidden_places({p.relative_to(site).as_posix(): page.ids for p, page in pages.items()}, hide)
  print(f"checked {len(pages)} pages, {sum(len(p.links) for p in pages.values())} links, {len(found)} features")
  return errors


def hidden_places(pages, hide):
  """Errors for each page (path -> its ids) that is about a hidden group or has the place of a hidden entry."""
  names = [generate.slug(g) for g in generate.HIDDEN_GROUPS]
  return ([f"{p}: page of a hidden group" for p in pages if any(n in p for n in names)] +
          [f"{p}: hidden entry {i}" for p, ids in pages.items() for i in sorted(ids & hide)])


def resolve(here, path):
  parts = [x for x in here.split("/")[:-1] if x] if path else [x for x in here.split("/") if x]
  for x in path.split("/"):
    if x == "..":
      parts = parts[:-1]
    elif x not in ("", "."):
      parts.append(x)
  return parts


if __name__ == "__main__":
  problems = check(Path(sys.argv[1] if len(sys.argv) > 1 else generate.HERE / "site").resolve())
  if problems:
    sys.exit("\n".join(problems) + f"\ncheck_site.py: {len(problems)} problems")
  print("check_site.py: no private data, no broken link")
