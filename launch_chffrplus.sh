#!/usr/bin/env bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

source "$DIR/launch_env.sh"

function agnos_init {
  # TODO: move this to agnos
  sudo rm -f /data/etc/NetworkManager/system-connections/*.nmmeta
  rm -f /data/scons_cache/config.lock

  # set success flag for current boot slot
  sudo abctl --set_success

  # agnos20pnw: LTE-only carriers (docs/pnw/AGNOS20-PORT.md s10). Before manager: registration, athena and the
  # updaters need the network. The helper prints and writes /data/pnw/MODEM_DROPIN_FAILED on any failure itself;
  # this catches the case where it could not run at all. Time: normally about 3 s; up to about 1 min when stock
  # modem.py is slow to stop; every sudo/systemctl call inside has a limit, and `timeout` caps the whole run at 5 min.
  rm -f /data/pnw/MODEM_DROPIN_FAILED  # a marker from an earlier boot says nothing about this one
  if [ -f /usr/comma/modem.py ]; then
    MODEM_PNW_CMD=(/usr/bin/python3 "$DIR/openpilot/common/hardware/comma/modem_pnw.py" --install)
    if command -v timeout > /dev/null; then
      MODEM_PNW_CMD=(timeout 300 "${MODEM_PNW_CMD[@]}")
    else
      echo "!! no 'timeout' program: modem_pnw --install runs without the 5 min cap"
    fi
    "${MODEM_PNW_CMD[@]}"
    MODEM_PNW_RC=$?
    if [ "$MODEM_PNW_RC" -ne 0 ]; then
      echo "!! modem_pnw --install exited $MODEM_PNW_RC (124 = 5 min cap hit): LTE-only SIMs may not connect. See /data/pnw/MODEM_DROPIN_FAILED"
      mkdir -p /data/pnw
      [ -s /data/pnw/MODEM_DROPIN_FAILED ] || echo "modem_pnw --install exited $MODEM_PNW_RC at $(date -u +%FT%TZ)" > /data/pnw/MODEM_DROPIN_FAILED
    fi
  fi

  # Check if AGNOS update is required
  if [ "$(< /VERSION)" != "$AGNOS_VERSION" ]; then
    AGNOS_PY="$DIR/openpilot/common/hardware/comma/agnos.py"
    MANIFEST="$DIR/openpilot/system/hardware/comma/agnos.json"
    if "$AGNOS_PY" --verify "$MANIFEST"; then
      # agnos20pnw: reboot returns at once; wait for it instead of starting the updater (and the mismatch marker)
      sudo reboot && while true; do sleep 1; done
    fi
    "$DIR/openpilot/common/hardware/comma/updater" "$AGNOS_PY" "$MANIFEST"
    UPDATER_RC=$?
    # agnos20pnw (Rule 2): the updater returned without a reboot, so manager now starts on an AGNOS this
    # tree does not pin. Upstream starts the updater again without end; we keep the boot going (the car must stay
    # usable), but say so and leave a marker. docs/pnw/AGNOS20-PORT.md s6.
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

# fastcapnp3pnw: read and write one message with the library of fastcapnp/ in a process of its own. capnp/__init__.py handles an
# error of the library by itself, but a crash or a hang in it would stop every Python process, build.py too. Then all of them get pycapnp.
function check_fastcapnp {
  local limit="timeout 60"
  command -v timeout > /dev/null || { limit=""; echo "!! no 'timeout' program: the fastcapnp test runs without the 60 s limit"; }
  $limit python3 -c 'from openpilot.cereal import log
m = log.Event.new_message(logMonoTime=5)
m.init("carState").vEgo = 2.5
with log.Event.from_bytes(m.to_bytes()) as r:
  assert (r.which(), r.logMonoTime, r.carState.vEgo, str(r.carState.gearShifter)) == ("carState", 5, 2.5, "unknown"), r'
  local rc=$?
  if [ "$rc" -ne 0 ]; then
    echo "!! fastcapnp test exited $rc (124 = no answer in 60 s): pycapnp for all processes, more CPU time"
    export PNW_PYCAPNP=failed  # any value selects pycapnp; manager shows an alert for this one
  fi
}

function launch {
  # Remove orphaned git lock if it exists on boot
  [ -f "$DIR/.git/index.lock" ] && rm -f "$DIR/.git/index.lock"

  # Check to see if there's a valid overlay-based update available. Conditions
  # are as follows:
  #
  # 1. The DIR init file has to exist, with a newer modtime than anything in
  #    the DIR Git repo. This checks for local development work or the user
  #    switching branches/forks, which should not be overwritten.
  # 2. The FINALIZED consistent file has to exist, indicating there's an update
  #    that completed successfully and synced to disk.

  if [ -f "${DIR}/.overlay_init" ]; then
    find "${DIR}/.git" -newer "${DIR}/.overlay_init" | grep -q '.' 2> /dev/null
    if [ $? -eq 0 ]; then
      echo "${DIR} has been modified, skipping overlay update installation"
    else
      if [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
        if [ ! -d /data/safe_staging/old_openpilot ]; then
          echo "Valid overlay update found, installing"
          LAUNCHER_LOCATION="${BASH_SOURCE[0]}"

          mv "$DIR" /data/safe_staging/old_openpilot
          mv "${STAGING_ROOT}/finalized" "$DIR"
          cd "$DIR"
          # releases before the openpilot/ move can't swap AGNOS on newer AGNOS, use ours
          [ ! -L system/hardware/tici/agnos.json ] && /data/safe_staging/old_openpilot/openpilot/common/hardware/comma/agnos.py --verify system/hardware/tici/agnos.json && sudo reboot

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
  # port0113: no agnos19-compat overlay on PYTHONPATH. This tree is made for the AGNOS 20.8 venv, and the overlay's
  # raylib 5.5 would hide the venv's. The folder /data/pnw/agnos19-compat stays on the device: 3devpnw needs it.
  ln -sfn "$(pwd)" /data/pythonpath
  export PYTHONPATH="$PWD"

  # submodule package symlinks for PYTHONPATH imports on device.
  # on PC these come from editable installs via pyproject.toml / uv.
  ln -sfn msgq_repo/msgq msgq
  ln -sfn opendbc_repo/opendbc opendbc
  ln -sfn rednose_repo/rednose rednose
  ln -sfn teleoprtc_repo/teleoprtc teleoprtc
  ln -sfn tinygrad_repo/tinygrad tinygrad

  # hardware specific init
  if [ -f /AGNOS ]; then
    agnos_init
  fi

  # write tmux scrollback to a file
  tmux capture-pane -pq -S-1000 > /tmp/launch_log

  # start manager
  cd openpilot/system/manager
  check_fastcapnp  # before build.py, which loads capnp too
  if [ ! -f "$DIR/prebuilt" ]; then
    ./build.py
  fi
  ./manager.py

  # if broken, keep on screen error
  while true; do sleep 1; done
}

launch
