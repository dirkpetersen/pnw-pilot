#!/usr/bin/env bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

source "$DIR/launch_env.sh"

function agnos_init {
  # agnos19-compat: clear a stale SCons CacheDir lock (0.11.2 does this in agnos_init).
  # The device ran 0.11.2 builds before pnw; a killed build can leave this lock and
  # stall `scons --cache-populate`.
  rm -f /data/scons_cache/config.lock

  # TODO: move this to agnos
  sudo rm -f /data/etc/NetworkManager/system-connections/*.nmmeta

  # set success flag for current boot slot
  sudo abctl --set_success

  # TODO: do this without udev in AGNOS
  # udev does this, but sometimes we startup faster
  sudo chgrp gpu /dev/adsprpc-smd /dev/ion /dev/kgsl-3d0
  sudo chmod 660 /dev/adsprpc-smd /dev/ion /dev/kgsl-3d0

  # agnos20pnw: LTE-only carriers (docs/pnw/AGNOS20-PORT.md s10). Before manager: registration, athena and the
  # updaters need the network. The helper prints and writes /data/pnw/MODEM_DROPIN_FAILED on any failure itself;
  # this catches the case where it could not run at all. Time: normally about 3 s; up to about 1 min when stock
  # modem.py is slow to stop; every sudo/systemctl call inside has a limit, and `timeout` caps the whole run at 5 min.
  rm -f /data/pnw/MODEM_DROPIN_FAILED  # a marker from an earlier boot says nothing about this one
  if [ -f /usr/comma/modem.py ]; then
    MODEM_PNW_CMD=(/usr/bin/python3 "$DIR/system/hardware/tici/modem_pnw.py" --install)
    if command -v timeout > /dev/null; then
      MODEM_PNW_CMD=(timeout 300 "${MODEM_PNW_CMD[@]}")
    else
      echo "!! no 'timeout' program: modem_pnw --install runs without the 5 min cap"
    fi
    "${MODEM_PNW_CMD[@]}"
    MODEM_PNW_RC=$?
    if [ $MODEM_PNW_RC -ne 0 ]; then
      echo "!! modem_pnw --install exited $MODEM_PNW_RC (124 = 5 min cap hit): LTE-only SIMs may not connect. See /data/pnw/MODEM_DROPIN_FAILED"
      mkdir -p /data/pnw
      [ -s /data/pnw/MODEM_DROPIN_FAILED ] || echo "modem_pnw --install exited $MODEM_PNW_RC at $(date -u +%FT%TZ)" > /data/pnw/MODEM_DROPIN_FAILED
    fi
  fi

  # Check if AGNOS update is required
  if [ $(< /VERSION) != "$AGNOS_VERSION" ]; then
    AGNOS_PY="$DIR/system/hardware/tici/agnos.py"
    MANIFEST="$DIR/system/hardware/tici/agnos.json"
    if $AGNOS_PY --verify $MANIFEST; then
      # agnos20pnw: reboot returns at once; wait for it instead of starting the updater (and the mismatch marker)
      sudo reboot && while true; do sleep 1; done
    fi
    $DIR/system/hardware/tici/updater $AGNOS_PY $MANIFEST
    UPDATER_RC=$?
    # agnos20pnw (Rule 2): the updater returned without a reboot, so manager now starts on an AGNOS this
    # tree does not pin (e.g. 0.11.1-on-20.8 code on 19.7: no /dev/shm/modem, no modem.service). Keep the
    # boot going (the car must stay usable), but say so and leave a marker. docs/pnw/AGNOS20-PORT.md s6.
    mkdir -p /data/pnw
    echo "os=$(< /VERSION) pinned=$AGNOS_VERSION updater_rc=$UPDATER_RC at=$(date -u +%FT%TZ)" > /data/pnw/AGNOS_MISMATCH
    for _i in 1 2 3; do
      echo "!! AGNOS MISMATCH: running $(< /VERSION), this tree pins $AGNOS_VERSION, updater exited $UPDATER_RC."
      echo "!! LTE/GPS/network code expects the pinned AGNOS. Marker: /data/pnw/AGNOS_MISMATCH"
    done
  else
    rm -f /data/pnw/AGNOS_MISMATCH
  fi
}

function launch {
  # Remove orphaned git lock if it exists on boot
  [ -f "$DIR/.git/index.lock" ] && rm -f $DIR/.git/index.lock

  # Check to see if there's a valid overlay-based update available. Conditions
  # are as follows:
  #
  # 1. The DIR init file has to exist, with a newer modtime than anything in
  #    the DIR Git repo. This checks for local development work or the user
  #    switching branches/forks, which should not be overwritten.
  # 2. The FINALIZED consistent file has to exist, indicating there's an update
  #    that completed successfully and synced to disk.

  if [ -f "${DIR}/.overlay_init" ]; then
    find ${DIR}/.git -newer ${DIR}/.overlay_init | grep -q '.' 2> /dev/null
    if [ $? -eq 0 ]; then
      echo "${DIR} has been modified, skipping overlay update installation"
    else
      if [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
        if [ ! -d /data/safe_staging/old_openpilot ]; then
          echo "Valid overlay update found, installing"
          LAUNCHER_LOCATION="${BASH_SOURCE[0]}"

          mv $DIR /data/safe_staging/old_openpilot
          mv "${STAGING_ROOT}/finalized" $DIR
          cd $DIR

          echo "Restarting launch script ${LAUNCHER_LOCATION}"
          unset AGNOS_VERSION
          exec "${LAUNCHER_LOCATION}"
        else
          echo "openpilot backup found, not updating"
          # TODO: restore backup? This means the updater didn't start after swapping
        fi
      fi
    fi
  elif [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
    # ownerfix2pnw (review): this case used to boot the old version with no message
    echo "!! a finalized update is staged but ${DIR}/.overlay_init is missing; NOT installing it, booting the current version"
  fi

  # handle pythonpath
  ln -sfn $(pwd) /data/pythonpath
  # agnos19-compat: overlay of 17.2-era wheels this 0.11.1 tree needs but AGNOS 19.6's
  # baked venv dropped (bzip2/libjpeg/libyuv/casadi/raylib/... — see AGNOS19-COMPAT.md).
  # Overlay lives in /data (survives reflash). PYTHONPATH is searched before the venv
  # site-packages, so the overlay intentionally shadows 19.6's newer builds (raylib 6.x,
  # shared ffmpeg) with the 5.5 / static builds this 0.11.1 tree is written against.
  export PYTHONPATH="$PWD:/data/pnw/agnos19-compat/site-packages"

  # agnos19-compat: loggerd/encoderd/bootlog link the venv's SHARED comma_deps_ffmpeg
  # (libavformat/avcodec/avutil.so.NN). On 17.2 that dep was static; on 19.6 it is shared and its
  # lib dir is NOT on the default loader path, so loggerd dies at start with "libavformat.so.61:
  # cannot open shared object" -> manager reports "process not running loggerd" the moment you
  # engage. Put the venv ffmpeg lib dir on the loader path. (av/PyAV never runs on the car, so this
  # can't shadow its bundled libs.)
  export LD_LIBRARY_PATH="/usr/local/venv/lib/python3.12/site-packages/ffmpeg/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

  # agnos19-compat: SELF-PROVISION the overlay on a from-scratch install (a factory reset wipes
  # /data, and there is no SSH to stage it by hand). The overlay tarball is a normal file in the repo
  # (not git-LFS), so the installer's clone already carries it; extract it here — BEFORE build.py
  # imports bzip2/casadi/pyray — if /data has no overlay yet. No network, no pip. See AGNOS19-COMPAT.md.
  # agnos20pnw: AGNOS 20 has no zstd program, so `tar --zstd` fails there; the venv's zstandard unpacks it.
  if [ ! -d /data/pnw/agnos19-compat/site-packages ] && [ -f "$DIR/agnos19-compat/overlay.tar.zst" ]; then
    echo "agnos19-compat: staging venv overlay from bundled tarball..."
    # unpack beside it and move it in whole, so an interrupted boot does not leave half an overlay that counts as staged
    rm -rf /data/pnw/agnos19-compat/unpack
    mkdir -p /data/pnw/agnos19-compat/unpack
    if tar --zstd -xf "$DIR/agnos19-compat/overlay.tar.zst" -C /data/pnw/agnos19-compat/unpack \
      || (set -o pipefail; /usr/local/venv/bin/python3 -c 'import sys, zstandard; zstandard.ZstdDecompressor().copy_stream(open(sys.argv[1], "rb"), sys.stdout.buffer)' \
           "$DIR/agnos19-compat/overlay.tar.zst" | tar -xf - -C /data/pnw/agnos19-compat/unpack); then
      mv /data/pnw/agnos19-compat/unpack/site-packages /data/pnw/agnos19-compat/
    fi
    rm -rf /data/pnw/agnos19-compat/unpack
  fi

  # overlayassert2pnw (CLAUDE.md Rule 2 -- nothing fails silently): VERIFY the overlay is actually
  # there before we depend on it. The steps above can fail without stopping the boot, and if
  # the tarball is missing the `if` simply skips. In all
  # of those cases PYTHONPATH below points at a directory that does not exist and EVERY openpilot
  # process dies on `import xattr` / `import capnp` -- which surfaces to the driver as a generic
  # "process not running" with no hint of the real cause. Cost of getting this wrong once already:
  # a whole morning attributing healthy uploads to a phantom backend failure.
  #
  # Deliberately does NOT abort the boot. If the overlay is gone the device is already broken, and
  # exiting here would remove the operator's remaining recovery paths (SSH, the UI, updated) instead
  # of adding any. So: complain unmissably, leave a marker a later process or a human can find, and
  # let the boot continue. Cheap file probes only -- no python spawn on the boot path.
  OVERLAY_SP=/data/pnw/agnos19-compat/site-packages
  OVERLAY_MISSING=""
  for _pkg in xattr capnproto casadi pyray serial; do
    [ -e "$OVERLAY_SP/$_pkg" ] || OVERLAY_MISSING="$OVERLAY_MISSING $_pkg"
  done
  if [ -n "$OVERLAY_MISSING" ]; then
    mkdir -p /data/pnw/agnos19-compat
    echo "missing:$OVERLAY_MISSING staged_from=$DIR/agnos19-compat/overlay.tar.zst at=$(date -u +%FT%TZ)" \
      > /data/pnw/agnos19-compat/OVERLAY_BROKEN
    for _i in 1 2 3; do
      echo "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
      echo "!! agnos19-compat OVERLAY IS BROKEN OR MISSING:$OVERLAY_MISSING"
      echo "!! openpilot processes WILL fail to import and manager will report them dead."
      echo "!! Expected at $OVERLAY_SP -- see AGNOS19-COMPAT.md / docs/DEVICE-TOOLBOX.md."
      echo "!! Marker written to /data/pnw/agnos19-compat/OVERLAY_BROKEN"
      echo "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
    done
  else
    rm -f /data/pnw/agnos19-compat/OVERLAY_BROKEN   # recovered -> clear the stale marker
  fi

  # hardware specific init
  if [ -f /AGNOS ]; then
    agnos_init
  fi

  # write tmux scrollback to a file
  tmux capture-pane -pq -S-1000 > /tmp/launch_log

  # start manager
  cd system/manager
  if [ ! -f $DIR/prebuilt ]; then
    ./build.py
  fi
  ./manager.py

  # if broken, keep on screen error
  while true; do sleep 1; done
}

launch
