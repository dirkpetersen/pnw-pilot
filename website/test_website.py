#!/usr/bin/env python3
"""Tests of the generator and of the privacy check. Run: python3 -m unittest test_website (in this folder)."""
import re
import unittest

import check_site
import generate

SOURCE = generate.SOURCE.read_text(encoding="utf-8")


class TestGenerate(unittest.TestCase):
  def test_all_entries_are_written(self):
    entries, groups, settings = generate.parse(SOURCE)
    pages, snippets = generate.build(entries, groups, settings)
    total = int(re.search(r"^\| all \| (\d+) \|", SOURCE, re.M)[1])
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


if __name__ == "__main__":
  unittest.main()
