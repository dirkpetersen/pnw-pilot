# AGNOS 20.8 port of pnw-pilot (branch `agnos20pnw`)

Owner request 2026-12-17: "create a new branch that migrates pnw-pilot to AGNOS 20 and keeps all my fancy WiFi
network features". This is Path A of `~/gh/comma/docs/AGNOS20-ANALYSIS-2026-11-24.md`: keep openpilot 0.11.1
(`3devpnw`, old layout) and run it on AGNOS 20.8, the version openpilot 1.0 pins (commaai `e3ede2a5b`).

Status: code complete off-device, **not tested on the device**. Nothing is pushed. The branch is based on
`origin/3devpnw` `cf6f6c65e`. The review fixes were made on four branches off `0330231e6` (`agnos20-hw`,
`agnos20-net`, `agnos20-pin`, `agnos20-ui`), each reviewed by Gemini 4 Carbon, and merged into `agnos20pnw` with
merge commits (no conflicts). On 2026-12-19 two independent audits (Claude Fable, Gemini 4 Carbon) checked every
feature against the AGNOS source; the confirmed faults are fixed on `agnos20-audit` (section 9). This document
describes the result with those fixes.

## 1. What AGNOS 20.8 changes for us

Source: `commaai/agnos-builder` `65b6cbf` (VERSION 20.8) against `a0ec3fe` (19.7).

| Area | AGNOS 20.8 | Effect on 0.11.1 + pnw |
|---|---|---|
| Modem | No ModemManager, no `mmcli`. `modem.service` runs `/usr/comma/modem.py`: AT port links `/dev/modem_at0` (AT) and `/dev/modem_at1` (PPP), shared through `flock` on `/dev/shm/modem.lock`; `pppd` on **`ppp0`**, IPv4 only (`AT+CGDCONT=1,"IP",...`); default route metric 1000 + table 1000; DNS through `resolvectl`; state JSON in **`/dev/shm/modem`**. APN from `GsmApn`, roaming from `GsmRoaming`. 20.7 moved data to the modem's USB Ethernet; **20.8 reverted that** (`65b6cbf`), so 20.8 = the 20.6 modem design. | Every ModemManager / NM `lte` path in our tree is dead. See section 3. |
| NetworkManager | `ppp*`/`wwan*` are `managed=0`. NM still runs `netplan generate` itself, so saved WiFi profiles in `/data/etc/netplan` still load. | WiFi, hotspot and the cost ladder keep working through `nmcli`. NM's global connectivity no longer sees LTE. |
| Firewall | `rules.v4`/`rules.v6`: INPUT drop on `wwan0`/`ppp0` except RELATED/ESTABLISHED; FORWARD policy ACCEPT. | Tethering NAT (iptables-legacy) does not depend on the interface name. Verify on device. |
| CPU / IRQ | `/usr/comma/init`: background services in a cpuset on cores 0-1, every IRQ and `default_smp_affinity` = 3. `comma.sh` no longer caps the CPU clock. `comma.service` moves itself to the app group (all cores, RT allowed). | Our `default_smp_affinity=f` write undid that, and the clock cap was lost. Fixed (section 3.6). |
| Display | `magic.py` holds DRM master and hands it out over `/tmp/drmfd.sock` (same protocol as 19.7). Adreno `libEGL_adreno.so`, `libGLESv2_adreno.so`, patched `libgbm.so` stay in the image. Weston and the old-updater shim are gone. | See section 4. |
| Build | No GCC. `clang`/`clang++` = LLVM 20 (`/usr/local/bin` links), `cc`/`c++` -> clang-20. **Most apt `-dev` packages are gone**, among them `libusb-1.0-0-dev` and `libx264-dev`; also the programs `zstd` and `iwlist`, udev, `libOpenCL.so`. | pandad and loggerd did not build without fixes (section 2). |
| Venv | `uv.lock` 19.7 -> 20.8: `six` removed; `nanobind`, `pyserial 3.5`, `tzdata` added; `pycryptodome 3.23 -> 4.2`, `python-dateutil 2.9 -> 4.0`, `pillow 12 -> 13`, `evdev 1.9 -> 2.0`, `cython 3.2.9 -> 3.3.0`, `scons 4.10.1 -> 4.11.1`, `numpy 2.5.1 -> 2.5.4`, `pyjwt 2.13 -> 2.15.1`; Python still 3.12; `pycapnp 2.1.0` unchanged. The `comma-deps-*` upstream versions are the same but every build is new (`post98` -> `post105`; `raylib` `post112`, `zeromq` `post103`). | Overlay unchanged (section 2). |
| Partitions | The OTA manifest writes xbl, xbl_config, abl, aop, devcfg, boot, system (`package_ota.py`: `ota=True`); of these xbl, abl, boot, system change, the rest are byte-identical to 19.7. System image is 2 GB. Modem, dsp, tz and the other firmware partitions are flash-tool only (`ota=False`), so 20.8 does not touch them. **First AGNOS bump on this device that writes a new xbl/abl** (19.6 -> 19.7 did not). | All 7 are A/B on the 3X, but not in the same way: xbl/xbl_config sit on the two UFS boot LUNs (`xbl_a`/`xbl_b` on different `sdX`) and the slot is picked by the UFS boot-LUN register; abl is picked by GPT type GUID (active gets the abl GUID, the other a dormant GUID); boot/system by GPT slot bits. 20.8's `abctl --set_active` sets all three (read in `abctl` at 20.8). Rollback is a slot switch while the other slot still holds 19.7 (section 6.3). |

## 2. Python userspace and build (stage 2)

- **The `/data/pnw/agnos19-compat` overlay is still needed and does not change.** 20.8's venv is 19.7's plus the
  small delta above, so the packages 0.11.1 needs and 19.6 dropped (bzip2, libjpeg, libyuv, casadi, raylib 5.5,
  aiohttp closure, av, xattr, crcmod, json-rpc, ...) are still missing from the venv. `pyserial 3.5` is back in the
  venv; the overlay's `serial` is the same 3.5 and shadows it. The self-provision from
  `agnos19-compat/overlay.tar.zst` and the overlay assert in `launch_chffrplus.sh` are unchanged.
- **Major bumps checked off-device** (x86 probe venv with the exact 20.8 versions): `from Crypto.Hash import CMAC,
  SHA512`, `from Crypto.Cipher import AES`, `from Crypto.PublicKey import RSA` (pycryptodome 4.2.0), `PIL.Image`,
  `ImageDraw`, `ImageFont` (pillow 13.0.0), `dateutil.parser` (4.0.0): all import and run. No 0.11.1 code imports
  `six`, `evdev` (only `tools/sim`) or `dateutil`.
- **aarch64 build in the real 20.8 system (2026-12-19).** The `system` image of our manifest (hash checked) was
  unpacked on the laptop and its own tools (clang 20.1.2, SCons 4.11.1, Cython 3.3.0, numpy 2.5.4, arm-none-eabi-gcc)
  built this tree with `scons --minimal` under `qemu-aarch64`, against the image's and the overlay's files only:
  **exit 0** for everything except the models: pandad, loggerd, encoderd, bootlog, camerad, bridge, the panda
  firmware, both MPC solvers, locationd, all Cython modules, the font atlas. `ldd` finds every library, 38 daemon and
  UI modules import, bootlog runs, the Qualcomm kernel compiler (`libllvm-qcom.so`) compiles a test kernel, and the
  overlay unpacks with the lines of `launch_chffrplus.sh`. The same build with the build files before the audit fails
  with `'libusb-1.0/libusb.h' file not found` and `cannot find -lx264`.
  **Not proven:** the model compile (`selfdrive/modeld`, needs the GPU) and anything at run time on the kernel,
  screen, pandas or cameras. Scripts and logs: `~/mnt/d/TEMP/comma/agnos20/audit/sysroot/`.
  (An earlier version of this section said "83 files, 0 failures". That check used the laptop's x86 headers and did
  not link, so it missed both faults.)
- `SConstruct` sets `CC=clang`/`CXX=clang++` on larch64; 20.8 provides both names. `libusb` comes from the venv (static, on 19.7 and
  20.8 both). `x264` is linked only off-device: the device's `libavcodec.so` has it inside.

## 3. Design per area (stage 3 and 5)

### 3.1 Hardware layer (`system/hardware/tici/hardware.py`, `hardwared.py`, `lpa.py`) - commit `dbc26c1ea`, review fixes `agnos20-hw` `afa0902e8`

Port of the hardware parts of upstream `1a93104` ("modem.py") and upstream 1.0's `hardware.py`, **without** adding
openpilot's own modem process (AGNOS runs it).

- `get_modem_state()` reads `/dev/shm/modem`; `{}` when missing (modem.service not running) or unreadable (logged).
  A field of the wrong type (or `null`) is dropped and logged, so every reader gets its default instead of a crash
  (types as AGNOS 20.8 modem.py writes them). `{}` means "unknown", never "modem down".
- Network type is decided by the default route first: the lowest-metric IPv4 default route in `/proc/net/route`
  (a split route such as `0.0.0.0/1` is not a default route). `wlan*` = wifi, `eth*` = ethernet. Cell only when the
  default route is on `ppp*`/`wwan*` **and** the modem state is `connected`; then its `network_type`
  (`nr`/`lte`/`utran`/`umts`/`gsm`, any case). An unmapped generation is logged and reads `none`. A stale
  "connected" state left by a hung modem.py does not make a cell type when there is no ppp0 route. With the hotspot
  up, wlan0 has no default route, so the type is LTE, as before.
- Metering is also decided by the route read at that moment (not by the network type, which can be older):
  - route unreadable -> metered (logged);
  - `ppp*`/`wwan*` -> LTE: no ICCID known or a Webbing SIM -> metered; else the `GsmMetered` param (default "1").
    **An unset param is metered and logged**, never cheap;
  - no default route -> not metered, unless a link was just up (the next one may not be up yet);
  - `eth*` -> base class (not metered);
  - `wlan*` -> NM's `Metered` of the device that owns the route (`GetDeviceByIpIface`, not `PrimaryConnection`,
    which can be another link). NM `no`/`guess-no` -> not metered; `yes`/`guess-yes` -> metered; `unknown` or a
    failed D-Bus read -> metered (logged);
  - any other interface (VPN, USB tether) -> metered (logged).
  `hardwared` starts with `networkMetered = true` until its first hardware read.
- Strength (`signal_quality`), SIM info, IMEI, network info, modem version, temperatures and `wwanTx/wwanRx`
  (now ppp0 byte counters) come from the state file. `get_imei` raises until an IMEI is known (registration retries).
  `NetworkInfo.channel` is UInt16: an EARFCN above 65535 (LTE bands 66/71) is sent as 0 (it is still in `extra`).
  Non-numeric modem temperatures are dropped and logged (a bad value would kill hardwared's publish thread).
- `configure_modem()` and the eSIM prime `esim.nmconnection` are removed (modem.py configures the modem).
  `reboot_modem()` = `/usr/comma/lte/lte.sh start` with a 120 s limit (resets and powers the modem up by GPIO, as
  upstream `e3ede2a5b`'s LPA does; on 20.8 `systemctl restart modem` no longer power cycles it, and an eSIM switch
  needs that). It does not start or stop modem.service: modem.py re-initializes when the AT port comes back.
  While the AT port is gone modem.py goes to its reconnect state **without** logging "PPP fail", so a reset does
  not trip the LTE guard. The only caller is `esim.py` after `--switch`/`--delete`, and in this tree's LPA those
  (and `download`/`nickname`) are stubs that return without doing anything (as in `3devpnw`, not changed by
  this port), so in practice it is a plain modem reset. qcomgpsd (onroad) loses its diag port on a modem reset
  and is not restarted on a crash: **do not reset the modem with the ignition on.** `restart_modem.sh` removed.
- `hardwared`: no ModemManager restarts. **Rule 2:** `report_modem_state()` logs an error when `/dev/shm/modem`
  goes missing and a warning when it returns (on change only).
- `lpa.py`: AT port `/dev/modem_at0`; every command opens the port under `/dev/shm/modem.lock` and closes it before
  the lock is released (as modem.py does, so no fd survives a modem.service restart). The lock wait is limited to
  **30 s** (`LOCK_TIMEOUT_S`), then a `TimeoutError` names the command that was not sent. The whole reply is limited
  to 15 s (`REPLY_TIMEOUT_S`; URCs restart the 5 s per-line timeout, so a reply without OK/ERROR would otherwise
  keep the lock). No D-Bus fallback; a port that cannot open raises. A failed first ISD-R open is retried at the
  next use.

### 3.2 qcomgpsd - commit `354c04dc7`, review fixes `agnos20-ui` `3b009d4e6`

- `at_cmd()` holds `/dev/shm/modem.lock` (as upstream 1.0), so its replies no longer interleave with modem.py's.
  The lock wait is limited to **30 s** (`AT_LOCK_TIMEOUT`, the same limit as the LPA), then it logs an error and
  raises; the port is never used without the lock. While it holds the lock, a write is limited to 5 s
  (`write_timeout`) and the whole reply to 15 s (`AT_REPLY_TIMEOUT`), as in the LPA.
- An `ERROR`/`+CME ERROR` reply is logged once per change (command and reply). `wait_for_modem()` logs the real
  reason the modem does not answer (port permission, lock, no reply, a reply without `+QGPS:`), once per change of
  reason, and logs an error once when `/dev/modem_at0` has been missing for 60 s (modem.service not running, or
  the tree booted on 19.7).
- XTRA time: injected at setup when the system time is valid; otherwise deferred and sent once from the main loop
  when the time becomes valid. Both paths log "XTRA time injected" when the modem accepts it; a rejection is
  logged, not reported as injected.
- After `AT+QGPS=1` it checks that GNSS is on and logs an error if not.
- The SIGINT/SIGTERM handler releases the lock of an AT command it interrupted (else its own teardown would wait
  on it), ignores further signals, and exits even when the teardown fails (logged).
- **Lost: AGPS/XTRA assistance injection.** It used `mmcli --location-inject-assistance-data`. Upstream 1.0 removed it
  too, and its on-device tests were already skipped on AGNOS 17 ("XTRA injection via QMI needs debugging"), so it
  probably did not work on 19.7 either. qcomgpsd logs this once per start. Cold fixes can be slower.

### 3.3 Cellular settings UI - commit `ae25ba4e4`

`WifiManager.update_gsm_settings()` (it edited the NM `lte` profile) is removed, as upstream `1a93104` did. The
Settings > Network rows (roaming, APN, cellular metered) only write `GsmRoaming`, `GsmApn`, `GsmMetered`;
modem.py reconnects when APN or roaming change. Same on the mici layout.

APN check (`valid_apn()`, review fix `5a3ac9be6`): modem.py puts `GsmApn` unescaped into `AT+CGDCONT=1,"IP","<apn>"`
and does not check the reply. Both settings layouts store an APN only if it is 1-100 characters of letters, digits,
`.`, `-`, `_`; anything else shows an "Invalid APN" dialog (3X; "invalid APN" on mici) and keeps the old value. An empty entry removes `GsmApn`.

### 3.4 Network arbiter (`network_arbiterd.py`, `lte_guard.py`) - commit `9553c7a12`

Unchanged, because they only ever used `nmcli` for WiFi: perpetual tethering, single-radio flip-back and the
autoconnect repair, priority networks, the cost ladder (netcosttier, three-state metered, KarlMoik metered,
Hannelore/Visitor), the manual pin, the geo-gate and home learning, the captive portal (Peak Visitor), the
link-usable check (`IP4-CONNECTIVITY` of wlan0).

Changed (the LTE side):

| Item | 19.7 | 20.8 (this branch) |
|---|---|---|
| PDN-throttle detection | NM journal `pdn-ipv4-call-throttled` | `journalctl -u modem --since -60s`: >= 4 `PPP fail` lines since the last `route set up for` (the last dial that got an address), and the modem state does not say "no network" (`searching`, `not_registered`, `denied`). modem.py dials again after 3 fails only when it is registered, so a dead zone gives 3 and does not park LTE. An unreadable journal is logged. |
| Journal read | `journalctl` | `sudo journalctl` (without journal group rights it exits 0 with no lines, which would read as "not throttled") |
| Park / unpark | `mmcli --disable/--enable` + `nmcli con down/up lte` | `sudo systemctl stop/start modem`; a failed systemctl is logged as an error |
| LTE has IP | `ip addr show wwan0` | modem state `connected` with `ip_address`; no modem state, or one without either field (hardware.py drops a field of the wrong type) = unknown, the guard holds that tick (logged when the journal shows PPP fails) |
| `network2xnor_lte_signal` | `mmcli --signal-get` (+ operator from `mmcli -J`) | same event and fields from `/dev/shm/modem`: operator; rsrp/rsrq/rssi from `AT+QENG="servingcell"`; snr = QENG sinr/5 - 20 dB (EG25 manual, **unverified**); CSQ rssi when not LTE |

The pure `decide_lte_guard()` state machine is unchanged. Around it (`_lte_guard_tick()`, review fixes `agnos20-net`
`4b271233f`), the guard state follows what modem.service really is, so the arbiter can never leave it stopped:

- A park is marked **before** `systemctl stop`; the park ends only when `systemctl start` worked. A failed start
  stays parked and is retried every 20 s, with an error log each time. A failed stop parks for 20 s without
  escalation, then starts the service again.
- `PPP fail` lines from before the last stop or start are not counted again: the journal is read only 60 s after
  it (the journal window).
- At daemon start the arbiter always runs `systemctl start modem` (a no-op when it runs), because an earlier
  instance may have died while parked. On exit (manager stop = SIGINT, SIGTERM, SIGHUP from `tmux kill-session`,
  or an exception) a park is undone in `finally`, with further signals ignored and a 3.5 s limit (manager sends
  SIGKILL at 5 s); a failed start is logged as an error.
- A death that skips `finally` (SIGKILL, OOM, segfault) is covered by `restart_if_crash=True` for
  `network_arbiterd` in `process_config.py` (added at the merge, `4ad611eef`): the new process runs the start-up
  start. Before, LTE stayed down until the next manager start.
- `lte_guard.LTE_THROTTLE_GUARD` (code constant, `True`) is the one switch for the guard (owner decision 7.2). With
  it off, the start-up start still runs.

### 3.5 Other consumers (no code change needed)

- Uploader (metered rules, 50 MB/day metered budget, priority-network relax), athena, `curvedb_updated`
  (unmetered wait), `updated` (fetch on any link, logs the link) and the sidebar all read
  `deviceState.networkType/networkMetered`, which come from 3.1.
- Tailscale (`tailscale_pnw`) uses `HARDWARE.get_network_type()`; `/dev/net/tun` is 666 on 20.8.
- Tethering NAT (wifi_manager and the arbiter): the MASQUERADE rule matches the AP subnet, not an interface, so it
  works with `ppp0`. `ip_forward` handling unchanged. On 20.8 `iptables` **is** `iptables-legacy`
  (`Dockerfile.agnos`), so NetworkManager's own shared-mode rules now load too, next to ours (6.2 test 13).
- `location_servicesd` net log: the `iface` field now reads `ppp0` for LTE (was `wwan0`). Analysis scripts that
  filter on `wwan0` must accept `ppp0`.
- **IPv6 over the modem is gone**: modem.py dials IPv4 only and AGNOS firewalls cellular IPv6. The 2026-09 problem
  (map downloads leaving over LTE IPv6 while on WiFi) cannot happen on 20.8.
- `mapd_configd` downloads on any network (unchanged).

### 3.6 CPU / IRQ - commit `ba5e30a66`

Port of upstream `c089b82d9`: no `default_smp_affinity=f` write; msm_vidc and i2c_geni IRQs to core 2; sensord on
core 2 at RT 10 with its IRQ on core 2. The sensord IRQ is found by its action name `sensord` (upstream
`f37cf702d`), not a fixed number, and the affinity is read back; a missing IRQ or a failed write is logged and the
IMU keeps running (it only costs latency). Not ported: upstream `d0800d005e`
(radard/plannerd core 5 -> 6; a UI-timing change, not AGNOS).

Clock cap: AGNOS 19.7's `comma.sh` wrote `scaling_max_freq` 1689600 for both clusters; 20.8 does not.
`set_power_save(False)` now does (upstream `c01b8be96`).

Core use that changes with 20.8 (not changed by us, tests 5 and 6 in 6.2):
- **The UI stays on core 0** (core 1 since 2026-12-30, `JETLINK2PNW.md`), which AGNOS now gives to its background services and IRQs. `ui.py` starts on core 0 and
  asks for core 5 on each frame, but `set_core_affinity()` (`common/realtime.py`, pnw patch) filters the request with
  the process's current mask ({0}), not with the online cores, so the move never happens. Same on 19.7, where core 0
  was an ordinary core. Not changed here: the fix puts the UI on the core of plannerd and radard (owner decision 7.9).
- modeld and dmonitoringmodeld really run on core 7 (on 19.7 the same filter with `isolcpus=6,7` very probably left
  them floating on 0-5).

### 3.7 How the four parts fit together (checked at the merge)

- **One AT port lock.** modem.py, the LPA and qcomgpsd all use `flock` on `/dev/shm/modem.lock`, one AT exchange
  per hold. The LPA and qcomgpsd both give up waiting after 30 s and say so, and give up on a reply after 15 s
  (the lock can be held up to about 20 s: the last line read has its own 5 s timeout). modem.py waits without a limit only while it initializes, and otherwise skips a poll when the port is
  busy.
- **modem.service vs lte.sh.** The LTE guard parks LTE with `systemctl stop modem` and unparks with `start`.
  `reboot_modem()` runs `lte.sh start` and does not touch modem.service. While the guard has LTE parked, a modem
  reset leaves the modem idle until the guard's start; it does not end the park early. A reset while LTE runs
  does not trip the guard (no "PPP fail" lines while the AT port is gone, 3.1).
- **Two questions, two sources.** "Is LTE the link?" (network type, metering) is answered by the ppp0 default
  route. "Does LTE have data?" (the guard's healthy check) is answered by the modem state (`connected` +
  `ip_address`), because with WiFi up LTE has no default route but can still be healthy. modem.py installs the
  ppp0 routes itself (pppd runs with `nodefaultroute`) in the same poll that writes `connected`, so the two agree
  within one poll. A stale "connected" state can only stop the guard from parking, never make it park.
- **Known edge:** with the ppp0 default route up but `network_type` still `unknown` (first poll after a connect
  skipped because the AT port was busy), the network type reads `none` until the next poll; metering still reads
  the route as LTE (metered). Tailscale needs two `none` reads 30 s apart to stop and the uploader waits one
  cycle, so a one-poll gap does not matter; a lasting `unknown` would (6.2 step 4 counts "is not mapped").
- **GsmMetered** is read only by `hardware.py` (LTE metering) and written only by the two settings layouts. The
  arbiter does not read it.

## 4. UI on 20.8 (stage 4)

Finding from the code, not from a device: **the 0.11.1 UI should draw on 20.8 without changes.**

- The overlay's raylib 5.5 (`_raylib_cffi...so`) needs `libGLESv2_adreno.so`, `libEGL_adreno.so`, `libgbm.so`,
  `libdrm.so.2` (`readelf -d`). 20.8 ships all four (`Dockerfile.agnos` keeps `libgbm.so` and the Adreno libs;
  `trim.sh` removes only Mesa's). No stock 20.8 program uses GL any more: our UI is the only GL client, and upstream
  does not test GL on the 20.5-20.8 kernels.
- A slow or missing D-Bus at UI start no longer ends the UI process (upstream `c089b82d9`); it is logged
  and the WiFi page stays empty ("Scanning...") until the next UI start. The arbiter uses `nmcli`, so WiFi itself is not
  affected.
- raylib 5.5 asks magic for the DRM fd over `/tmp/drmfd.sock` ("COMMA: Failed to open socket to magic"); 20.8's
  magic.py serves the same protocol as 19.7's.
- Upstream moved its UI to CPU drawing for its new raylib 6 build (`c089b82d9`, `raylib_comma` links only `drm`).
  That is their choice for raylib 6, not a removal of GL from AGNOS: 20.8 still links `libEGL.so.1`/`libGLESv2.so.2`
  to Adreno "because raylib COMMA needs Adreno".
- Risk that stays: only a device shows whether the GL shaders and the EGL camera view (`system/ui/lib/egl.py`)
  render. If the screen stays on the comma logo, SSH still works (section 6 rollback).

## 5. Feature matrix

| Feature | Status off-device | Needs on-device check |
|---|---|---|
| AGNOS pin 20.8 + upgrade from 19.7 | done (`c341b2f94`; manifest byte-identical to upstream `e3ede2a5b`) | flash, `/VERSION` |
| Rollback to 19.7 | procedure 6.3, slot check 6.0.1 | slot check before and after the flash |
| Overlay / build | libusb and x264 link fixed; built in the real 20.8 rootfs under emulation (section 2) | first-boot build log, models |
| Fresh install (empty `/data`) | overlay unpack without the `zstd` program fixed | 6.2 test 17 |
| Raven aux panda over USB | pandad opens the USB node itself when AGNOS has not yet | 6.2 test 4 |
| AGNOS mismatch at launch | marker `/data/pnw/AGNOS_MISMATCH` + console warning (`5ae432933`) | 6.1 step 5 |
| LTE type, strength, metered, wwan counters | done, route-first, tested (62 tests with the LPA tests) | deviceState fields, 6.2 step 4 |
| Modem state robustness (types, channel > 65535, temps) | done, tested | deviceState on band 66/71 |
| GsmApn / roaming / cellular-metered settings | done; APN check, tested | change APN, bad APN refused, watch reconnect |
| Arbiter: tethering, priority nets, cost ladder, pin, geo-gate, captive portal | unchanged code | each, section 6 |
| PDN-throttle guard | reworked (heuristic); state follows modem.service, start at daemon start/exit, `restart_if_crash`; no park in a dead zone; tested (38 tests) | journal text, stop/start, kill test (6.2 step 9) |
| LTE signal telemetry | reworked | event values vs a phone |
| Tethering NAT + DNS for clients | unchanged code | client TCP test |
| Tailscale | unchanged code | `tailscale status` on LTE and WiFi |
| Uploader / curvedb / updated metered rules | unchanged (deviceState) | metered flag on LTE, KarlMoik, iPhone |
| qcomgpsd | lock with 30 s limit, 5 s write / 15 s reply limit, error replies and a missing AT port logged, deferred XTRA time; tested (11 tests) | GPS fix time, log lines |
| AGPS injection | **lost** (logged) | - |
| eSIM LPA (`esim.py` list) | lock with 30 s limit, 15 s reply limit, port per command; tested. Switch/delete/download/nickname are no-op stubs (as in `3devpnw`) | `esim.py` list |
| sensord IRQ on core 2 | by action name, read back | `/proc/irq/<n>/smp_affinity_list` |
| UI | expected to draw | screen |

## 6. On-device test plan

Do it parked, on **home WiFi (Hannelore, unmetered)**: the AGNOS download is large and the first boot rebuilds.
Keep a second way to reach the device (`ssh comma@comma-remote` over Tailscale and the LAN IP). Never on the
friends' channel.

### 6.0 Before

Two facts drive every step in 6.0, 6.1 and 6.3 (read from the code, `system/updated/updated.py`,
`launch_chffrplus.sh`, `system/hardware/tici/agnos.py`):

- **`updated` will undo a manual checkout.** It writes `UpdaterTargetBranch` every loop, so on this device the
  param says `3devpnw`. After `git checkout agnos20pnw` it still fetches `3devpnw`. On 19.7 that only stages
  `3devpnw` for the next boot; on 20.8 it sees `19.7 != 20.8` and **background-flashes 19.7 into the other slot**
  (`abctl --set_unbootable` on it first, then a full download over any link, metered too), and the next boot
  swaps back to 19.7. So **`DisableUpdates=1` for the whole bench test**, set before the checkout.
- **`agnos.py --verify` cannot find a slot that was already active once.** `swap()` zeroes the 64-byte marker
  after the `system` image (`full_check: false`) of the slot it activates. Every slot this device has booted has
  a zeroed marker, so `--verify` on it fails, and `launch_chffrplus.sh` then starts the updater (the "Update
  Required" screen; Install re-downloads and re-flashes that slot). So the rollback never uses the boot-time
  `--verify` path; it checks the slot with a full hash (6.0.1) and switches it with `abctl`.

1. Record the state: `cat /VERSION` (19.7), `abctl --boot_slot` (write down the slot letter: **this is the 19.7
   slot**, expected `_b` since 2026-09-05), `git -C /data/openpilot rev-parse HEAD`,
   `cat /data/params/d/UpdaterTargetBranch /data/params/d/GsmMetered /data/params/d/GsmApn /data/params/d/GsmRoaming`
   (note missing ones), `cat /data/continue.sh` (must be `cd /data/openpilot` + `exec ./launch_openpilot.sh`;
   AGNOS 20.8's `comma.sh` still just runs `/data/continue.sh`), `nmcli -t -f NAME,TYPE con show`,
   `sudo ls /data/etc/netplan/`.
2. Back up `/data/etc/netplan` and `/data/etc/NetworkManager` to `/data/pnw/backup-agnos19/` (root, keep modes).
   **Also copy `/data/params/d`, `/data/pnw` (without large logs) and that backup to the laptop.** A flash-tool
   recovery (6.3 D) may not keep `/data`; I have not verified what flash.comma.ai keeps.
3. `GsmMetered` must be `1` (LTE metered). If missing, set it: `echo -n 1 > /data/params/d/GsmMetered`.
4. `echo -n 1 > /data/params/d/DisableUpdates`, then wake `updated` so it reads it now
   (it can sleep 90 min between checks): `pkill -USR1 -f '[s]ystem.updated.updated'` (SIGUSR1 = "check"; the
   brackets stop `pkill` matching the SSH shell). Repeat `cat /data/params/d/UpdaterState` until it says
   `updates paused` (seconds when idle; a fetch or AGNOS flash already running finishes first).
   Then `sudo rm -rf /data/safe_staging/finalized` (a staged overlay would otherwise replace the checkout at
   boot). Check: `ls /data/safe_staging/finalized` fails with "No such file".
5. Partition layout (read-only): `ls -l /dev/disk/by-partlabel/ | grep -cE ' (xbl|xbl_config|abl|aop|devcfg|boot|system)_[ab] '`
   must print **14**, and `readlink -f /dev/disk/by-partlabel/xbl_a /dev/disk/by-partlabel/xbl_b` must name two
   different disks (the two boot LUNs). Anything else: stop, the A/B assumptions of this section do not hold.
6. Slot check of the **running** 19.7 slot against `3devpnw`'s manifest (6.0.1), e.g. `SLOT=b`. It must print
   `SLOT MATCHES MANIFEST`. This proves the check works on this device and that the 19.7 slot is byte-exact now.
   **Known exception (measured 2026-12-20):** on this device `system_b` is BAD against the manifest, only because the
   AGNOS `pip`/`uv` shim ran `resize2fs` (no file data differs). For `system` compare the sha256 of its first
   4718592000 bytes before the flash with the same hash after it (6.1 step 6, 6.3 A.5): equal = intact. On 2026-12-20
   it was `7e40185ebeaa62f4d7aa8691c84e8bda484428ba439cd0a2b2446b9ff3f12b4d`. The other six must be OK.
   In any other case: if `system` is BAD, the 19.7 rootfs was changed on disk at some point: stop and tell the owner, because then
   a slot switch back cannot be proven safe (rollback would need 6.3 B, a full re-flash).
7. Getting the branch to the device needs an owner decision (section 7.1).

#### 6.0.1 Slot check (read-only)

Hashes the first `size` bytes of each partition of one slot and compares them with the manifest's `hash_raw`
(the same test as `agnos.py`'s full check, but it opens the disks read-only and writes nothing). Python stdlib only,
so `/usr/bin/python3` works on 19.7 and 20.8. About 1 minute (system is 4.7 GB on 19.7).

```bash
cd /data/openpilot
git show origin/3devpnw:system/hardware/tici/agnos.json > /tmp/agnos-19.7.json   # or the checked-out file, see 6.3
grep -c '"name"' /tmp/agnos-19.7.json                 # must be 7
SLOT=b                                                # the slot that must hold the image: a or b
sudo /usr/bin/python3 -I - /tmp/agnos-19.7.json "$SLOT" <<'PY'
import hashlib, json, sys
manifest, slot = sys.argv[1], sys.argv[2]
bad = 0
for p in json.load(open(manifest)):
  path = f"/dev/disk/by-partlabel/{p['name']}_{slot}"
  h, left = hashlib.sha256(), p['size']
  try:
    with open(path, 'rb') as f:
      while left > 0:
        b = f.read(min(1 << 20, left))
        if not b:
          break
        h.update(b)
        left -= len(b)
    ok = left == 0 and h.hexdigest() == p['hash_raw'].lower()
  except OSError as e:
    print(f"ERROR {path}: {e}")
    ok = False
  bad += not ok
  print("OK " if ok else "BAD", p['name'], path)
print("SLOT MATCHES MANIFEST" if bad == 0 else f"{bad} PARTITION(S) DO NOT MATCH: STOP")
sys.exit(1 if bad else 0)
PY
echo "exit=$?"                                        # 0 = every partition matches
```

Tested off-device with fake partition files: match, missing partition, one changed byte inside `size`, and a
partition shorter than `size` (the last three exit 1). The hash rule was checked against the real 20.8 `abl`
image (`sha256` of the unpacked image = `hash_raw`).

### 6.1 Flash

1. Gate: `selfdriveState.enabled == False`, checked in its own tool call. Parked, on Hannelore.
2. `cd /data/openpilot && git fetch <source> agnos20pnw && git checkout agnos20pnw && git submodule update --init --recursive`;
   `git status --porcelain | wc -l` = 0; `grep -c 'AGNOS_VERSION="20.8"' launch_env.sh` = 1.
   Clean build (after the gate only: it deletes the running binaries, so the device is not usable to drive
   until the reboot): `cd /data/openpilot && PYTHONPATH=/data/openpilot:/data/pnw/agnos19-compat/site-packages PATH=/usr/local/venv/bin:$PATH scons -c > /tmp/scons-clean.log 2>&1; echo exit=$?` (must be `exit=0`; read the log if not), then `rm -rf /data/scons_cache` (a build cache; it refills). SCons keys do not include the compiler, so
   without this the first 20.8 boot would reuse every 19.7-built object and the clang-20 build would stay untested.
3. `sudo reboot`. (The tap-reset guard file is `/tmp/booted` on 19.7 and `/run/comma-booted` on 20.8. `comma.sh` makes
   it at its first run after a boot; a `touch` is only needed on 19.7 before a stack restart **without** a reboot.
   Never remove it: without it the next start of `comma.sh` can begin a tap reset.)
4. `launch_chffrplus.sh` sees 19.7 != 20.8; `--verify` of the other slot fails (not flashed yet), so the **19.7
   updater shows "Update Required" and waits for a tap on Install** (19.7 still has the updater display shim).
   Install downloads the 7 images (about 497 MB of `.xz`: system 481 MB, boot 14 MB, the rest small; HEAD sizes 2026-12-17), writes them to the other slot
   only, verifies each by full hash, swaps and reboots. The 19.7 slot is only changed in its GPT attributes.
   No headless path here on purpose: Install runs upstream's flash + `swap()` as one tested unit.
   If the updater returns without a reboot (download failed, dismissed), launch starts manager on 19.7, which
   builds with 19.7's clang and writes `/data/pnw/AGNOS_MISMATCH`: stop the stack first as in 6.3 A.2 c-d
   (`pgrep -fc '[m]anager.py|[b]uild.py|[s]cons|[s]ystem.updated.updated'` = 0), then repeat the step 2 clean,
   then step 3.
5. Check: `cat /VERSION` = 20.8; `abctl --boot_slot` is the other letter; `systemctl is-active modem magic comma`;
   `ls /data/pnw/AGNOS_MISMATCH` fails with "No such file" (`launch_chffrplus.sh` writes it when the updater
   returns without a reboot and manager starts on an AGNOS the tree does not pin).
6. Slot check (6.0.1) of the **old** slot again with the 19.7 manifest: must still print `SLOT MATCHES MANIFEST`.
   This is the proof that the rollback target survived the flash. Keep `DisableUpdates=1`.

### 6.2 Checks (record results in `drives/<date>/agnos20-bench/DRIVE_REPORT.md`)

Two lists. **A** has the tests from the two 2026-12-19 audits, ordered by risk: do them in this order and stop at the
first fail of tests 1-4. **B** has the checks per feature ("6.2 step N" elsewhere in this document = list B). In commands, `PY` means
`PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo:/data/pnw/agnos19-compat/site-packages /usr/local/venv/bin/python3`.
Count matches (`grep -c`), do not `grep | head`. In the raw text of the table `\|` means `|`.

**Write down on 19.7 before the flash** (baseline): `readlink -f /dev/input/by-path/platform-894000.i2c-event`;
`cat /sys/class/input/event2/device/name`; `taskset -cp <pid>` and `chrt -p <pid>` of the processes in test 5;
`modelV2.modelExecutionTime` and `frameDropPerc` of a drive; `deviceState.cpuTempC` max after 30 min onroad;
`NetworkManager --print-config | grep -A4 -i connectivity`; the count of saved WiFi networks.

#### A. By risk

| # | Risk if it fails | Test | Pass |
|---|---|---|---|
| 1 | no openpilot at all | **Build.** B step 1, plus `cd /data/openpilot; for b in system/loggerd/loggerd system/loggerd/encoderd system/loggerd/bootlog system/camerad/camerad selfdrive/pandad/pandad; do echo "$b $(LD_LIBRARY_PATH=/usr/local/venv/lib/python3.12/site-packages/ffmpeg/install/lib ldd $b \| grep -c 'not found')"; done`; `ldd selfdrive/pandad/pandad \| grep -c libusb` | build ends without the "failed to build" window; 0 for each; 0 (libusb is static) |
| 2 | no touch, **no error anywhere** | **Touch input number.** raylib 5.5 opens the fixed path `/dev/input/event2`; on 20.8 the number depends on the probe order. `readlink -f /dev/input/by-path/platform-894000.i2c-event`; `cat /sys/class/input/event2/device/name`; tap a Settings row. Repeat the `readlink` on 5 cold boots | `/dev/input/event2` each time; the same name as on 19.7; the row reacts. Another number needs a rebuilt raylib: use rollback 6.3 |
| 3 | no screen | **UI draws.** Home, Settings, onroad camera view with lane lines. `tmux capture-pane -pt comma -S -3000` : count of `COMMA: Initialized successfully`; counts of `COMMA: Failed`, `Unexpected Qualcomm`; swaglog counts of `EGL initialization failed`, `Failed to create EGL image`; `pgrep -f selfdrive.ui.ui` twice, 60 s apart; "color correction" lines as on 19.7 | 1 or more; 0; 0; the same PID |
| 4 | Tesla without its aux panda; CAN errors | **Both pandas.** Raven, **cold boot with the ignition on**: `lsusb` shows `3801:ddcc` or `bbaa:ddcc`; `ls -l /dev/bus/usb/*/*`; first `pandad.flash_and_connect` log says "2 panda(s) found"; `pandaStates` has 2 entries; count of "was not accessible yet, opened it" (how often the new fix was needed). Unplug and replug the aux USB once (ignition off). 10 min onroad on each car: `pandaStates[0].spiErrorCount`. If the aux panda never appears, look at GPIO 30 (`HUB_RST_N`) first: 19.7 drove it high, 20.8 does not touch it | nodes `crw-rw-r--`; 2 pandas on the cold boot and after the replug; `spiErrorCount` does not grow; no "panda disconnected" |
| 5 | late control loops | **Cores and real-time.** Onroad: `taskset -cp`, `chrt -p`, `/proc/<pid>/cpuset` for the processes; `ps -eLo psr,comm \| awk '$1>=6' \| sort \| uniq -c` | modeld 7 FIFO 54; dmonitoringmodeld 7 FIFO 5; card/controlsd/selfdrived 4 FIFO 53; plannerd/radard 5 FIFO 51; pandad 3 FIFO 54; ui **0** FIFO 51 (3.6); cpuset `/`. On cores 6-7 only camerad, modeld, dmonitoringmodeld and kernel threads |
| 6 | heat, thermal shutdown | **CPU clock.** Onroad: `cat /sys/devices/system/cpu/cpufreq/policy{0,4}/scaling_{max_freq,governor}`; `deviceState.cpuTempC` max after 30 min | `1689600` and `performance` twice; not hotter than 19.7 |
| 7 | no engage, or late model | **Models.** `PY -c "from tinygrad import Device; print(list(Device.get_available_devices()))"`; `ls -l /dev/kgsl-3d0 /dev/ion`; on a drive `modelV2` and `driverStateV2` rate, `modelExecutionTime`, `frameDropPerc` | `QCOM` in the list (`CL` is not there on 20.8, correct); group `gpu`; 20 Hz each; not worse than 19.7 |
| 8 | panda flashed while driving | **Panda firmware.** First boot in Park. Swaglog "Panda firmware out of date, update required" | not logged (same compiler, same commit); if logged, the flash ends in Park |
| 9 | no cameras, no video | **Camera, encoder, sensors.** `ls -l /dev/v4l/by-path/ /dev/spidev0.0`; `pgrep -c loggerd`, `encoderd`, `camerad` with the ignition on; camera view; swaglog "sensord: ... IRQ" | 3 links; 1 each; picture; 0 |
| 10 | alerts not heard | **Sound.** Engage and disengage chimes, one `promptRepeat` alert; swaglog "soundd stream started", "micd stream started", "PortAudioError"; `ls -l /dev/snd/` | heard at normal volume; 1; 1; 0; group `audio` 660 |
| 11 | WiFi page dead, UI slow | **D-Bus at UI start.** 5 cold boots: swaglog "Failed to connect to system D-Bus", manager "Restarting ui"; Settings > Network fills in 10 s; swaglog "WiFi treated as METERED" over 1 h on Hannelore | 0; 0; yes; 0 or near 0 |
| 12 | LTE off when needed | **LTE guard, dead zone.** After a drive through a known dead zone: swaglog "stopping modem.service" against the `PPP fail` lines of `sudo journalctl -u modem -o cat -b`. Also B step 9 | no park from the dead zone; a park only after 4 or more `PPP fail` lines in 60 s with no `route set up for` between them |
| 13 | hotspot without internet | **Tethering rules.** B step 7, plus `sudo iptables-legacy -S FORWARD` and `-t nat -S` (NetworkManager's own rules now load next to ours); then hotspot off and back to client WiFi | a page loads on the phone, names resolve; our two ACCEPT rules are there; WiFi reconnects |
| 14 | WiFi choice wrong | **NetworkManager.** Saved network count as on 19.7 (minus `lte`), also after a second boot; `nmcli con modify <saved> connection.autoconnect yes; echo $?`; `NetworkManager --print-config \| grep -A4 -i connectivity`; `nmcli -g GENERAL.IP4-CONNECTIVITY dev show wlan0` | same count; 0; same connectivity config as on 19.7 |
| 15 | no remote access | **Tailscale.** B step 11, plus `ls -l /dev/net/tun` and swaglog `mode=kernel` | `crw-rw-rw-`; kernel mode; SSH works on WiFi and on LTE |
| 16 | background data stops | **Overlay modules and data daemons.** `PY -c "import xattr, jsonrpc, websocket, jwt, requests, dbus, zoneinfo; zoneinfo.ZoneInfo('America/Los_Angeles'); print('ok')"`; `LastAthenaPingTime` moves; `tail /data/pnw/curvedb-autoinstall.log` after one cycle (its loader child has a 600 MB address limit and numpy is new); `pgrep -c -x mapd` | `ok`; yes; no error; 1 |
| 17 | fresh install not usable | **Overlay unpack** (no factory reset needed): `mkdir -p /data/tmp/ovl; /usr/local/venv/bin/python3 -c 'import sys, zstandard; zstandard.ZstdDecompressor().copy_stream(open(sys.argv[1], "rb"), sys.stdout.buffer)' /data/openpilot/agnos19-compat/overlay.tar.zst \| tar -xf - -C /data/tmp/ovl; ls /data/tmp/ovl/site-packages \| wc -l; rm -rf /data/tmp/ovl` | 38 |
| 18 | a later AGNOS update cannot switch slots | **Slot tool rights as `comma`** (read-only): `sg=$(ls /sys/class/block/sdb/device/scsi_generic); for d in /dev/$sg /dev/sdb /dev/sdc /dev/sde; do [ -r $d -a -w $d ] && echo "ok $d" \|\| echo "NO $d"; done` | `ok` 4 times (group `disk`, 660) |
| 19 | wrong shutdown, wrong time, small faults | `cat /sys/class/hwmon/hwmon1/name /sys/class/hwmon/hwmon1/in1_input`; `stat -c %Y /var/tmp/power_watchdog` twice, 5 s apart; `date -u` and `clocks.valid` before the first time sync; in an SSH session `cat /proc/self/cgroup`; `git lfs version`; `ls -ld /sys/class/gpio/gpio{49,124,134,34,50,52,116}`; brightness changes with light, screen timeout gives `bl_power` 4 and a tap 0; `cat /sys/devices/platform/vendor/vendor:gpio-som-id/som_id`; Settings: SSH toggle, pairing QR code, Software > Check | `ina231`, 12000-14000; two times; `clocks.valid` false, then true; `user.slice` (not `ssh.service`, which has a 128 MB limit); 3.6.1; group `gpio`; yes; a number; all react |

#### B. Per feature

1. **Build/boot**: the build finished and the binaries come from clang 20: `/usr/bin/python3 -c "import sys;
   print(open(sys.argv[1],'rb').read().count(b'clang version 20'))" system/camerad/camerad` > 0 (clang writes its
   version into `.comment`; 19.7's clang is not 20; not checked on a device yet). 0 means the clang-20 build was
   not tested; manager procs up; no
   `UnknownKeyName`; `OVERLAY_BROKEN` absent. Count, do not `grep | head`.
2. **UI**: screen draws home, settings, onroad camera view (ignition on). If logo only: section 6.3.
3. **Modem state**: `cat /dev/shm/modem` (connected, ip_address, network_type, operator, extra). `ip -4 addr show
   ppp0`; `ip route` (ppp0 metric 1000, wlan0 600).
4. **deviceState**: `scripts/device-probe.sh msg deviceState`: networkType (wifi at home; cell4G with WiFi off),
   networkMetered (false on Hannelore, true on LTE, true on KarlMoik), networkStrength, networkStats wwanTx/wwanRx
   increasing on LTE, networkInfo.channel (0 when the EARFCN is above 65535). Swaglog has no "dropped fields of the
   wrong type" and no "is not mapped" line (count them).
5. **hardwared Rule 2 log**: `sudo systemctl stop modem` -> swaglog has "modem state /dev/shm/modem is MISSING";
   `start` -> "modem state is back".
6. **Arbiter / WiFi**: priority network join (Hannelore), leave range -> hotspot up (perpetual tethering), single
   radio flip-back, autoconnect repair, cost ladder with the iPhone and KarlMoik (KarlMoik stays metered),
   manual pin, captive portal on Peak Visitor (`/data/captive_portal_last.json`).
7. **Tethering**: phone joins the hotspot; on the phone a TCP/TLS fetch works over LTE (not ping, the carrier
   blocks ICMP). On the device: `sudo iptables-legacy -t nat -S POSTROUTING` has the MASQUERADE rule;
   `sysctl net.ipv4.ip_forward` = 1; client DNS resolves (dnsmasq -> systemd-resolved -> ppp0 DNS).
8. **LTE signal telemetry**: `network2xnor_lte_signal` events appear about once a minute on change; compare
   rsrp/rssi with `AT+QENG` by hand and snr with the old 19.7 values (section 3.4 says the scale is unverified).
9. **Throttle guard**: `sudo journalctl -u modem -o cat --since -10min | grep -c "PPP fail"`; confirm the text
   matches. A forced test (an APN that the carrier refuses makes pppd fail; it must pass the APN check, e.g.
   `wrong.apn`) shows "stopping modem.service", then a start after 30 s. Reset `GsmApn` after.
   **Kill test** (while parked from the forced test): `sudo pkill -KILL -f '[s]ystem.networkd.network_arbiterd'`;
   within a few seconds manager logs "Restarting network_arbiterd" and `systemctl is-active modem` = `active`.
   **Stop test**: with LTE parked, `tmux kill-session -t comma`; `systemctl is-active modem` = `active` after it.
10a. **APN check**: Settings > Network > APN `a"b` is refused with the "Invalid APN" dialog and `GsmApn` is unchanged.
10. **Uploads**: on LTE only the small logs go (50 MB/day budget), on Hannelore/iPhone all; `API_HOST` still the
    PNW gateway.
11. **Tailscale**: `tailscale status` online on WiFi and on LTE; SSH over `comma-remote` on LTE.
12. **GPS**: qcomgpsd log has the AGPS warning once; "XTRA time injected" once; count 0 of "GNSS is not on",
    "held by another process", "no OK/ERROR", "missing for 60 s", "without +QGPS"; time to first fix after a cold
    boot (outside).
13. **eSIM**: `PYTHONPATH=/data/openpilot ... system/hardware/esim.py` lists profiles. Do **not** run `--switch` or
    `--delete`: they do nothing in this LPA but still reset the modem (3.1), and the list after it fails on the
    closed ISD-R channel.
13a. **sensord IRQ**: `grep sensord /proc/interrupts` gives the IRQ; its `smp_affinity_list` = 2; swaglog has no
    "sensord: ... IRQ" error.
14. **Cars**: panda connects on the Lightning and the Tesla (Raven aux black panda over USB, 20.8 permissions);
    camerad, modeld, engage on a short drive. Core use: `cat /dev/cpusets/cgroup.procs` holds the openpilot procs.
15. **Data**: `/sys/class/net/ppp0/statistics/rx_bytes` over the first 30 min after boot (map re-download check).

### 6.3 Rollback to 19.7 (step by step)

The other slot keeps 19.7 until the next AGNOS flash into it. Only two things write that slot: `updated`
(background AGNOS flash after a fetch) and the launch-time updater (after a tap on Install, or `agnos.py` by
hand). The procedure keeps both away from it, proves the slot is intact, and only then switches.

**Never, during a rollback:**
- Do not `git checkout 3devpnw` and just reboot. On 20.8, `3devpnw`'s `--verify` of the 19.7 slot fails (zeroed
  marker, 6.0) and the updater starts; Install (if the old updater draws at all on 20.8; BluePilot `5f5103654`
  says it does not) sets the 19.7 slot unbootable and re-flashes it. A failed download then leaves no 19.7 slot.
- Do not set `DisableUpdates=0` before the device is on 19.7 and the tree pins 19.7.
- Do not tap Install on an "Update Required" screen. SSH in instead.
- Do not use tap-reset / factory reset (wipes `/data`: SSH key, overlay, params).
- Do not mark the 20.8 slot unbootable. It is the fallback if 19.7 does not come up.

**A. The other slot still holds 19.7 (normal case).** All over SSH, as `comma`.

1. Gate: `selfdriveState.enabled == False`, in its own tool call. If that cannot be read because 20.8 never got
   openpilot running (build failed, manager crashed), the gate is instead `pgrep -fc '[s]elfdrived|[c]ontrolsd'`
   = 0 with the car parked; an unreadable gate is not "disengaged".
2. Stop every writer, in this order:
   a. `echo -n 1 > /data/params/d/DisableUpdates` (always first).
   b. If `pgrep -fc '[s]ystem.updated.updated'` > 0: wake it so it reads the param now (it can sleep 90 min
      between checks): `pkill -USR1 -f '[s]ystem.updated.updated'` (SIGUSR1 = "check"; the brackets stop `pkill`
      matching the SSH shell), and repeat `cat /data/params/d/UpdaterState` until it says `updates paused`
      (seconds when idle; a fetch or AGNOS flash already running finishes first, so it is not cut off mid-write).
   c. Stop the openpilot stack, so no `build.py`/`scons`/`manager` runs under the next steps and no `updated` can
      start later: `ls /run/comma-booted` (the 20.8 guard file, must exist), `tmux kill-session -t comma`, then `pkill -TERM -f '[s]ystem.updated.updated'`
      (it catches SIGHUP as "fetch now" and survives the tmux kill; SIGTERM ends it).
   d. Check: `pgrep -fc '[m]anager.py|[b]uild.py|[s]cons|[s]ystem.updated.updated'` = 0.
   If an AGNOS flash was running before the pause, the 19.7 slot may be half-written: step 5 will say so.
3. Find the 19.7 slot: `cat /VERSION` = 20.8; `abctl --boot_slot` = the running 20.8 slot; **the 19.7 slot is
   the other letter**. Slot number for `abctl`: `_a` = 0, `_b` = 1.
4. Code: `cd /data/openpilot && git checkout 3devpnw && git submodule update --init --recursive`;
   `git status --porcelain | wc -l` = 0; `grep -c 'AGNOS_VERSION="19.7"' launch_env.sh` = 1 (if `3devpnw` pins
   another version by then, stop: this procedure is for 19.7). `sudo rm -rf /data/safe_staging/finalized`;
   `ls /data/safe_staging/finalized` fails. `rm -f /data/pnw/AGNOS_MISMATCH` (3devpnw does not clear it).
   Build: `cd /data/openpilot && PYTHONPATH=/data/openpilot:/data/pnw/agnos19-compat/site-packages PATH=/usr/local/venv/bin:$PATH scons -c > /tmp/scons-clean.log 2>&1; echo exit=$?` (must be `exit=0`; read the log if not), then `rm -rf /data/scons_cache`, so 19.7 rebuilds and never reuses 20.8 objects.
5. Dry run, read-only: slot check (6.0.1) of the 19.7 slot with **the checked-out manifest**
   (`cp system/hardware/tici/agnos.json /tmp/agnos-19.7.json`, `SLOT=<19.7 letter>`). This checks exactly the
   image the `3devpnw` tree pins. It must print `SLOT MATCHES MANIFEST` and `exit=0`. If not: do not switch, use B.
6. Switch: `sudo abctl --set_active <19.7 slot number>`. The output must contain
   `lun as boot lun`, must not contain `No such file or directory` (the check `agnos.py`'s `swap()` makes), and no
   line may start with `abctl:` (20.8's abctl exits 0 even when it fails; it prints the marker only after it read
   back the boot-LUN register). It writes the GPT of all three disks first and the
   boot-LUN register last, so a failure can leave a half switch (19.7 abl/boot/system marked active, 20.8 xbl
   still selected). If the marker is missing: do not reboot and do not power off. Run it once more; if it still
   fails, switch back at once with `sudo abctl --set_active <20.8 slot number>` (must print the marker), then
   `git checkout agnos20pnw` (+ submodules) so code and OS agree, and tell the owner. If the switch back also
   fails, keep the device powered and SSH open and stop: the next boot is not predictable.
7. `sudo reboot`.
8. Check: `cat /VERSION` = 19.7; `abctl --boot_slot` = the 19.7 letter; `git -C /data/openpilot rev-parse --abbrev-ref HEAD`
   = `3devpnw`; `ls /data/pnw/AGNOS_MISMATCH` fails; `mmcli -L` lists the modem; uploads run. Launch did not
   start an updater because 19.7 = 19.7.
9. Only now `echo -n 0 > /data/params/d/DisableUpdates` (the device's normal `3devpnw` state).

If 19.7 does not come up after step 7: `abctl --set_active` gave the 19.7 slot 7 boot retries and left the 20.8
slot bootable at a lower priority, so the bootloader should fall back to 20.8 once the retries are used up (the
slot that never reaches `abctl --set_success` in `agnos_init` is never marked good). This fallback was not
tested on this device. On 20.8 the `3devpnw` tree then shows "Update Required" (or the logo): do not tap, SSH in,
`git checkout agnos20pnw` to make code and OS agree again, reboot, and use B.

**B. The 19.7 slot is not intact (slot check failed, or a later flash overwrote it).** Re-flash it from the
`3devpnw` tree, headless, on unmetered WiFi (~1 GB download, 5-15 min of logo). `<letter>` below is the 19.7
slot's letter (`a`/`b`, not the number). After A.1-A.4:

1. Zero the 19.7 `system` marker **first**: `agnos.py` skips any `full_check: false` partition whose marker
   already matches, and a stale 19.7 marker survives a 20.8 flash (the 20.8 image is shorter and a block device
   is never truncated), so without this `system` would not be re-written:
   `sudo dd if=/dev/zero of=/dev/disk/by-partlabel/system_<letter> bs=1 seek=4718592000 count=64 conv=notrunc,fsync status=none`
   (4718592000 = the 19.7 manifest's `system` `size`: `grep -A6 '"name": "system"' system/hardware/tici/agnos.json`).
   Check it positively: `sudo dd if=/dev/disk/by-partlabel/system_<letter> bs=1 skip=4718592000 count=64 status=none | tr -cd '\0' | wc -c`
   must print **64** (a failed or empty read prints less).
2. Flash: `cd /data/openpilot && sudo PYTHONPATH=/data/openpilot:/data/pnw/agnos19-compat/site-packages
   /usr/local/venv/bin/python3 system/hardware/tici/agnos.py system/hardware/tici/agnos.json; echo exit=$?`
   (**no `--swap`**: it only flashes the inactive slot and does not activate it; each image is hash-checked while
   it is written; a failed download raises, `exit` not 0). It marks the target slot unbootable first; that slot
   was not usable anyway.
3. A.5 (slot check, must pass).
4. Zero the marker again exactly as in step 1 (the flash wrote it; `swap()` would zero it before switching, so
   a later `--verify` or a bootloader fallback cannot pass on the marker alone). The check must print 64.
5. A.6 (switch, with its failure handling), A.7-A.9.

**C. NetworkManager profiles:** if a saved WiFi network is missing after a switch, restore from
`/data/pnw/backup-agnos19/` (`sudo cp -a`, then `sudo nmcli con reload`). Check with `sudo grep` (the netplan files
are root-only, an empty grep as `comma` means nothing).

**D. Neither slot boots (no SSH on any network, screen dead after several minutes and power cycles):** reflash
from the laptop with the flash tool (flash.comma.ai, USB; follow its own instructions for this device). It
installs comma's current AGNOS (20.x), not 19.7, and may not keep `/data`, which is why 6.0 step 2 copies the
backups to the laptop. Then install `3devpnw` with the URL installer, and downgrade with B (the old updater may
not draw on 20.x, analysis section 1.2).

## 7. Decisions for the owner

1. How the branch gets onto the device for the bench test (it is never pushed by the coding session): push
   `agnos20pnw` to origin as a non-channel branch, or a manual git fetch from the laptop.
2. The PDN-throttle guard is a heuristic (>= 4 refused dials in a row in 60 s). Weak coverage that registers but
   refuses data can still trip it. Keep it (current: `LTE_THROTTLE_GUARD =
   True` in `lte_guard.py`), or set it to `False` on 20.8 until a real throttle is seen in the journal.
3. AGPS: accept the loss (upstream did), or build XTRA injection over AT (`AT+QFUPL` + `AT+QGPSXTRADATA`),
   which cannot be tested off-device.
4. When this reaches a channel, add to `TEST_PATHS` in the workbench's `~/gh/comma/scripts/check-channel-tip.sh` (workdir repo, not this tree) (exact floors, measured at
   the merge): `system/hardware/tests/test_agnos20_modem_pnw.py|62`, `system/qcomgpsd/tests/test_qcomgpsd_pnw.py|11`,
   `system/ui/lib/tests/test_valid_apn_pnw.py|12`, `system/networkd/tests/test_lte_agnos20_pnw.py|38` (also inside
   the existing `system/networkd/tests` path; listed so the file cannot vanish unseen),
   `system/hardware/tests/test_agnos20_tici_pnw.py|4`, `system/ui/lib/tests/test_wifi_dbus_start_pnw.py|4`,
   `selfdrive/pandad/tests/test_usb_nodes_pnw.py|6`.
5. Independent of this branch: `3devpnw` itself still downgrades with an updater that may not draw if a recovery
   reflash ever puts 20.x on the device (analysis section 4 item 3).
6. `AGNOS_MISMATCH` is shown on the boot console, as the marker file, and (since 2026-12-20, section 10) as a cloudlog
   error at manager start. An offroad alert is still not done (the bench test checks the marker by hand, 6.1 step 5).
7. The LPA's `switch`/`delete`/`download`/`nickname` are silent no-op stubs (pre-existing in `3devpnw`, upstream
   0.11.1). Make them raise "not supported" so `esim.py` cannot reset the modem for nothing?
8. Never push this branch (or a merge of it) to a branch a car tracks before the bench test passes. `updated`
   fetches on any link (updatemetered2pnw) and would background-flash 20.8 (~500 MB) over metered LTE, then switch
   OS at the next reboot. The flash itself only writes the inactive slot, so it is safe while driving, but it is
   not free and it changes the OS without the steps in section 6.
9. UI core (3.6). The fix is to drop the filter in `set_core_affinity()` (ask for the cores, ignore the error when they
   are offline, as upstream does). It moves the UI from core 0 to core 5, where plannerd and radard run at the same
   real-time priority, so a long UI frame can delay them. Upstream saw that end in a soft disable (radarState below 16 Hz) and moved
   those two to core 6 (`d0800d005e`): do both changes or none (none since 2026-12-31: UI on core 1, plannerd and radard on 5, `JETLINK2PNW.md`). Decide after the bench test shows the UI and plannerd timing on core 0.

## 8. Not verified (off-device limits)

UI drawing and touch; the model compile; modeld/camerad/pandad running on 20.8 (incl. the Raven black panda);
NM shared-mode DNS for tethering clients;
Tailscale through the 20.8 firewall; the QENG field order and SINR scale; the exact modem.py journal text on the
device; `GsmMetered`'s live value; `lte.sh start` run as `comma` (no sudo, as upstream) for an eSIM switch;
`restart_if_crash` bringing modem.service back after a SIGKILL; the `abctl` Python rewrite's slot switch on this device (6.3 A.6 checks its output); the bootloader's fallback
to the other slot after failed boots; the 6.0.1 slot check on the real disks; the first write of a new
xbl/abl to this device's inactive slot; what flash.comma.ai keeps in `/data`; LTE data used by the first boot.

## 9. Audit of 2026-12-19 (branch `agnos20-audit`)

Two independent audits (Claude Fable, Gemini 4 Carbon), each claim checked against the code, the AGNOS source and the
real 20.8 system image. Confirmed and fixed:

| Fault on 20.8 | Fix |
|---|---|
| pandad does not build: no libusb header or link library | `libusb` from the venv (static), `SConstruct` |
| loggerd/encoderd/bootlog do not link: no libx264 | link x264 only off-device |
| CPU clock cap gone | `set_power_save()` writes it |
| UI process ends when D-Bus is slow at start | any exception is caught and logged (upstream's fix) |
| LTE guard parks LTE in a dead zone | needs a 4th refused dial in a row (only a registered modem dials again) |
| overlay unpack needs the `zstd` program (fresh install only) | python `zstandard` fallback; unpacked aside and moved in whole |
| Raven aux panda can be missed on a cold boot (USB node still root only) | pandad opens the node itself |
| no WiFi list for athena `getNetworks`, silently | logged (the list itself stays missing) |
| hardwared ends when there is no `spi0` thread (not new in 20.8) | right exception name |
| `scripts/cell.sh` uses the removed NM `esim` profile | removed |

Checked and **not** real, so nobody "fixes" them: `abctl --set_active` needs no sudo (it opens `/dev/sgN`, group `disk`,
not `/dev/bsg/*`; upstream 1.0 runs it as `comma` too); qcomgpsd and the LPA do take `/dev/shm/modem.lock`; USB nodes
`root:root 664` are writable for `comma` (it is in group `root`; there is no `plugdev` rule in 20.8); modem.py has no GPS
code at all, so it injects no time; modem.py does apply a new APN at once (`_params_changed`).

## 10. LTE on an LTE-only carrier (2026-12-20, `system/hardware/tici/modem_pnw.py`)

**Cause.** AGNOS 20.8 `/usr/comma/modem.py` (`_do_searching()`) dials only when `AT+CREG?` (circuit-switched) AND
`AT+CGREG?` both say home or roaming. An LTE-only network has no CS domain. Measured on the device (US Mobile on Verizon,
311480, EG25-G): `+CREG: 2,3` (denied), `+CGREG: 2,1,...,7`, `+CEREG: 0,1`, `+COPS: 0,0,"US  Mobile",7`. modem.py stays in
SEARCHING forever and `/dev/shm/modem` says `registration: denied`. On 19.7 (ModemManager) the same SIM worked. Upstream
agnos-builder (65b6cbf) has the same code.

**Fix.** `modem_pnw.py` loads the stock `/usr/comma/modem.py` by path, replaces only `Modem._do_searching`, and calls the
stock `main()`. When CREG is home or roaming (CS registered), the new `_do_searching` calls the stock one: same dial rule,
same roaming veto, same published value, so normal CS+PS carriers behave exactly as stock. Only when CS is not registered
(denied, not_registered, searching, unknown: an LTE-only carrier) the data registration decides: `+CGREG`, else `+CEREG`,
home dials, roaming dials only when roaming is allowed (`GsmRoaming`), else it stays in SEARCHING and publishes `roaming`.
On that path `registration` in `/dev/shm/modem` is the PS value (so the LTE guard's "no coverage" check sees `home`, not
the CS `denied`). With no data registration it publishes the most telling real answer (CEREG, then CGREG, then CREG, a
real `searching`/`denied` before `unknown`). A missing AT answer (port busy) to CREG, or to either PS query while PS is
not registered, is no result: the published value stays. Every "not dialing" path goes through stock
`_searching_idle()`. `_do_searching` is the only place modem.py reads CREG; the CONNECTED state does not check
registration. Before it patches, it checks the module (`State`, `main`, the six methods, that `_do_searching` still sends
CREG and CGREG) and a probe `Modem()` (`S` is a dict, `_roaming_allowed` exists). If any check fails it prints
`modem_pnw: ERROR ... running STOCK modem.py` and runs stock modem.py unchanged. The wrapper's own lines are plain
stderr prints, not `logging`: a root-logger call before stock `main()` could configure logging first and drop stock's
INFO lines, among them `route set up for`, which the LTE guard counts.

**Install.** `/` is read-only. `launch_chffrplus.sh` (`agnos_init`, before the AGNOS update check and before manager,
so registration, athena and the updaters have LTE) runs `/usr/bin/python3 system/hardware/tici/modem_pnw.py --install`
when `/usr/comma/modem.py` exists, under `timeout 300` (if the `timeout` program exists; else it says so).
- Dry run first: it loads the installed `modem.py` as a script run would (its directory on `sys.path`, the module in
  `sys.modules`) and runs the patch checks. If it does not load or would not patch, no drop-in is installed (one from
  earlier in this boot is rolled back), stock `modem.py` runs unwrapped, and it is reported as a failure.
- It writes `/run/systemd/system/modem.service.d/pnw-lte-only.conf` (tmpfs, written again at every boot; temp file,
  then `mv`) with `ExecStart=/usr/bin/python3 -u /data/openpilot/system/hardware/tici/modem_pnw.py`, then runs
  `systemctl daemon-reload` and `systemctl try-restart modem.service`, waits 2 s, and checks with `sudo systemctl show
  modem` (sudo: PID 1 directly, no D-Bus, which may not be up this early). OK = ExecStart names `modem_pnw.py`, and the
  service is either active/running with a main PID whose cmdline is `modem_pnw.py`, or cleanly stopped
  (inactive/dead/success, as the LTE guard leaves it). Failed, auto-restart, deactivating, start-limit-hit, active
  without a main PID, or a PID that is gone is not OK.
- Not OK: `systemctl reset-failed modem.service` (a crash-looping wrapper hits the start limit fast, and then a plain
  restart is refused), `systemctl restart modem.service`, check again.
- A systemctl call that times out (20 s) is not a failure yet: systemd may still finish the job (stock modem.py can take
  more than 20 s to stop, each AT command has a 5 s timeout). A timed-out `daemon-reload` or `reset-failed` goes on to
  the restart; a timed-out `try-restart`/`restart` waits up to 30 s for the check to pass, then waits 2 s and checks
  again (a wrapper shows active at exec and can crash a moment later).
- After the explicit `restart` of the retry, a stopped service is not OK (restart always starts it); only after
  `try-restart` does inactive/dead/success count as parked by the LTE guard.
- Every failure once the drop-in may be in place rolls back to stock (remove the drop-in, `daemon-reload`,
  `reset-failed`, `restart`), then fails loudly. A drop-in that is already current counts as done only when the check
  passes. `try-restart` does not start a cleanly stopped modem.service; the guard's later `systemctl start` runs the
  wrapper. No wrapper file = no drop-in.
- Time: normally about 3 s; about 1 min when stock modem.py is slow to stop; `timeout 300` is the hard cap.
- Every failure prints `!! modem_pnw --install FAILED: <reason>` on the boot console and writes the reason to
  `/data/pnw/MODEM_DROPIN_FAILED`. The launch script removes that marker before each run (and on AGNOS without
  `/usr/comma/modem.py`), so a marker always belongs to this boot. At manager start, `manager_thread()` logs the content
  of `/data/pnw/MODEM_DROPIN_FAILED` and `/data/pnw/AGNOS_MISMATCH` as a cloudlog error when they exist.

The guard's journal reads are unchanged (same unit, same stock log lines).

**Verify on the device** (after the reboot that installs it):
1. `ls /data/pnw/MODEM_DROPIN_FAILED` says no such file; `grep modem_pnw /tmp/launch_log` shows `installed` or
   `already current and active`.
2. `sudo systemctl show modem -p ExecStart` names `modem_pnw.py`, and `cat /proc/$(sudo systemctl show modem -p ExecMainPID --value)/cmdline`
   contains `modem_pnw.py`.
3. `sudo journalctl -u modem -b | grep modem_pnw` shows `patched _do_searching` and then
   `CS registration denied, packet domain home: dialing on packet-domain registration`. A line
   `running STOCK modem.py` means AGNOS changed modem.py: the patch is not active.
4. `sudo journalctl -u modem -b | grep -c "route set up for"` is at least 1 (stock INFO lines still reach the journal).
5. `cat /dev/shm/modem` shows `"state": "CONNECTED"`, `"registration": "home"`, `"connected": true` and an `ip_address`.
6. `ip -4 addr show ppp0` has an address; `ip route` has the ppp0 default route.

Tests: `system/hardware/tests/test_agnos20_modem_lte_only_pnw.py` (also loads the real 20.8 modem.py when the audit copy is
on the machine). `system/hardware/tests` is in `scripts/check-channel-tip.sh` `TEST_PATHS` (workdir, 2026-12-20).
