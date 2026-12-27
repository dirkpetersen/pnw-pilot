#!/usr/bin/env bash
set -e

# port0113: git-lfs, with the server of .lfsconfig (our GitHub LFS). Upstream has its own client here (lfs.py), but that
# one reads only comma's Hugging Face bucket, and our own files (driving model, images) are not in it.
# The openpilot installer, op.sh and the release scripts call this file. updated.py calls git-lfs itself.
cd "$(dirname "$0")/.."

# AGNOS 20 has git-lfs only in the venv, not on the system PATH
if ! command -v git-lfs > /dev/null; then
  export PATH="/usr/local/venv/bin:$PATH"
  if ! command -v git-lfs > /dev/null; then
    echo "tools/lfs.sh: git-lfs not found on PATH or in /usr/local/venv/bin, LFS files stay pointers" >&2
    exit 1
  fi
fi

if [ "$1" = "install" ]; then
  exec git lfs install --local
fi

# Without the filter in git's config, `git lfs pull` writes no files and still exits 0, so pass it here
exec git -c "filter.lfs.clean=git-lfs clean -- %f" -c "filter.lfs.smudge=git-lfs smudge -- %f" \
         -c "filter.lfs.process=git-lfs filter-process" -c filter.lfs.required=true lfs "$@"
