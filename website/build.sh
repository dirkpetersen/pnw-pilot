#!/usr/bin/env bash
# Build and check the website. Each step stops the build when it fails.
set -euo pipefail
cd "$(dirname "$0")"
python3 -m unittest test_website
python3 generate.py
zensical build --clean --strict
python3 poster.py site/img/curve-database.svg
python3 check_site.py site
