# The pnw-pilot website

https://dirkpetersen.github.io/pnw-pilot/ , built with [Zensical](https://zensical.org). A push to `3devpnw` that changes this folder or
`PNW-PORT-0113-FEATURES.md` publishes it (`.github/workflows/pnw-pages.yaml`).

Build it here: `pip install -r requirements.txt && ./build.sh`. The result is in `site/`.

**Add a feature:** write its entry in `PNW-PORT-0113-FEATURES.md`, in both views, and raise the numbers in its tables. The list, the
timeline, the filter and the settings page come from that file (`generate.py`), and the build stops if an entry or a number is missing.
A new group also needs a line in `nav` in `zensical.toml`. Only a feature for the front needs a page by hand, in `docs/features/`.

**No driver monitoring** in the list or on the site (owner, 2026-12-28); a test checks it.

**Pictures of the curve database:** `snippets/curve-db/` and `snippets/curve.html` are drawn from private drives by a script outside of this repository. Do not put its data here.
`poster.py` puts the same pictures into one file for the download, `site/img/curve-database.svg`.

**Private data:** the site is public. `check_site.py` stops the build when it finds an address, a VIN, coordinates or a key.
