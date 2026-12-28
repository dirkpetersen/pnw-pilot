#!/usr/bin/env python3
"""Tests of the generator and of the privacy check. Run: python3 -m unittest test_website (in this folder)."""
import re
import unittest
import xml.etree.ElementTree as ET
from unittest import mock

import check_site
import generate
import poster

SOURCE = generate.SOURCE.read_text(encoding="utf-8")


class TestGenerate(unittest.TestCase):
  def test_all_entries_are_written(self):
    entries, groups, settings = generate.parse(SOURCE)
    pages, snippets = generate.build(entries, groups, settings)
    total = int(re.search(r"^\| all \| (\d+) \|", SOURCE, re.M)[1])
    total -= len(generate.hidden(entries, groups))
    self.assertEqual(total, sum(len(re.findall(r"\{ #f\d+ \}", p)) for p in pages.values()))
    self.assertEqual(total, snippets["features.html"].count("<li "))
    self.assertEqual(total, snippets["timeline.md"].count("<li>"))

  def test_a_lost_entry_is_an_error(self):
    first = re.search(r'^- <a id="f\d+">.*\n(?:  .*\n)+', SOURCE, re.M)[0]
    group = SOURCE[SOURCE.index("### Sound\n", SOURCE.index("## View 2")):SOURCE.index("### Wi-Fi", SOURCE.index("## View 2"))]
    for broken in (SOURCE.replace(first, ""), SOURCE.replace(group, ""), SOURCE.replace(first, first.replace(" (", " (x", 1)),
                   re.sub(r"^\| all \| \d+", "| all | 9999", SOURCE, flags=re.M), SOURCE.replace(first, first * 2)):
      self.assertNotEqual(broken, SOURCE)
      with self.assertRaises(generate.SourceError):
        generate.parse(broken)

  def test_hidden_entries_are_not_on_the_site(self):
    linked = re.search(r'^- <a id="f1"></a>.*\n  ', SOURCE, re.M)[0]
    source = SOURCE.replace(linked, linked + "See [the times](#f180). ")
    entries, groups, settings = generate.parse(source)
    hide = generate.hidden(entries, groups)
    self.assertEqual({str(n) for n in (2, 3, 4, 169, *range(178, 187), 233, 326, 459)}, hide)
    pages, snippets = generate.build(entries, groups, settings)
    self.assertNotIn("driver-monitoring.md", pages)
    everything = "\n".join([*pages.values(), *snippets.values()])
    self.assertIn("See the times. ", everything)
    self.assertNotIn("driver-monitoring", everything)
    self.assertNotIn("DisableSleepDetection", everything)
    self.assertEqual([], [n for n in hide if re.search(rf"#f{n}\b", everything)])
    for name, wrong in (("HIDDEN_GROUPS", ("No such group",)), ("HIDDEN_NUMBERS", ("9999",))):
      with mock.patch.object(generate, name, wrong), self.assertRaises(generate.SourceError):
        generate.build(entries, groups, settings)
    self.assertEqual([], check_site.hidden_places({"list/sound/index.html": {"f1"}}, {"f2"}))
    self.assertEqual(2, len(check_site.hidden_places({"list/sound/index.html": {"f2"}, "features/driver-monitoring/index.html": set()}, {"f2"})))

  def test_a_group_that_is_not_in_the_menu_is_an_error(self):
    toml = (generate.HERE / "zensical.toml").read_text(encoding="utf-8")
    entries, groups, settings = generate.parse(SOURCE)
    pages, _ = generate.build(entries, groups, settings)
    generate.check_nav(pages, toml)
    with self.assertRaises(generate.SourceError):
      generate.check_nav(pages | {"new-group.md": ""}, toml)


class TestPrivacy(unittest.TestCase):
  def test_private_data_is_found(self):
    # put together here, so that no search finds them in this file
    for text in ("ssh to 10.1." + "2.3", "VIN 1FT" + "6W3L", "https://x.execute" + "-api.us-west-2", "at 45." + "12345, -122." + "54321",
                 '{"lat": 45.' + '1234, "lon": -122.' + "1234}", "me@" + "example.com"):
      self.assertTrue(check_site.private_data(text), text)

  def test_normal_text_is_not(self):
    for text in ("openpilot 0.11.3 and Tailscale 1.102.4", "127.0.0.1 and 0.0.0.0", "1.57 / 1.45 / 1.40 s", '<path d="M10.1234 20.1234 1.2.3.4z"/>',
                 "commit 3444894f, 2026-04-17"):
      self.assertEqual([], check_site.private_data(text), text)

  def test_a_drawing_file_is_checked(self):
    self.assertIn(".svg", check_site.TEXT)


class TestPoster(unittest.TestCase):
  def test_poster_stands_alone_and_shows_only_the_drawing(self):
    svg = poster.poster()
    root = ET.fromstring(svg)
    self.assertEqual(len(poster.PANELS), len(root.findall("{*}svg")))
    self.assertNotIn("var(", svg)
    self.assertEqual([], check_site.private_data(svg))
    self.assertNotIn("data-", svg)
    self.assertNotIn("<!--", svg)
    for e in root.iter():   # whole pixels: a position with decimals must not be in the drawing
      self.assertNotIn(".", "".join(e.get(a, "") for a in ("d", "x", "y", "cx", "cy", "transform")))


if __name__ == "__main__":
  unittest.main()
