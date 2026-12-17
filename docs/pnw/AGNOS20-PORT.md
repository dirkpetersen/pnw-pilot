# AGNOS 20.8 port of pnw-pilot (branch `agnos20pnw`)

Owner request 2026-12-17: "create a new branch that migrates pnw-pilot to AGNOS 20 and keeps all my fancy WiFi
network features". This is Path A of `~/gh/comma/docs/AGNOS20-ANALYSIS-2026-11-24.md`: keep openpilot 0.11.1
(`3devpnw`, old layout) and run it on AGNOS 20.8, the version openpilot 1.0 pins (commaai `e3ede2a5b`).

Status: code complete off-device, **not tested on the device**. Nothing is pushed. The branch is based on
`origin/3devpnw` `cf6f6c65e`.

## 1. What AGNOS 20.8 changes for us

Source: `commaai/agnos-builder` `65b6cbf` (VERSION 20.8) against `a0ec3fe` (19.7).

| Area | AGNOS 20.8 | Effect on 0.11.1 + pnw |
|---|---|---|
| Modem | No ModemManager, no `mmcli`. `modem.service` runs `/usr/comma/modem.py`: AT port links `/dev/modem_at0` (AT) and `/dev/modem_at1` (PPP), shared through `flock` on `/dev/shm/modem.lock`; `pppd` on **`ppp0`**, IPv4 only (`AT+CGDCONT=1,"IP",...`); default route metric 1000 + table 1000; DNS through `resolvectl`; state JSON in **`/dev/shm/modem`**. APN from `GsmApn`, roaming from `GsmRoaming`. 20.7 moved data to the modem's USB Ethernet; **20.8 reverted that** (`65b6cbf`), so 20.8 = the 20.6 modem design. | Every ModemManager / NM `lte` path in our tree is dead. See section 3. |
| NetworkManager | `ppp*`/`wwan*` are `managed=0`. NM still runs `netplan generate` itself, so saved WiFi profiles in `/data/etc/netplan` still load. | WiFi, hotspot and the cost ladder keep working through `nmcli`. NM's global connectivity no longer sees LTE. |
| Firewall | `rules.v4`/`rules.v6`: INPUT drop on `wwan0`/`ppp0` except RELATED/ESTABLISHED; FORWARD policy ACCEPT. | Tethering NAT (iptables-legacy) does not depend on the interface name. Verify on device. |
| CPU / IRQ | `/usr/comma/init`: background services in a cpuset on cores 0-1, every IRQ and `default_smp_affinity` = 3. `comma.service` moves itself to the app group (all cores, RT allowed). | Our `default_smp_affinity=f` write undid that. Fixed (section 3.6). |
| Display | `magic.py` holds DRM master and hands it out over `/tmp/drmfd.sock` (same protocol as 19.7). Adreno `libEGL_adreno.so`, `libGLESv2_adreno.so`, patched `libgbm.so` stay in the image. Weston and the old-updater shim are gone. | See section 4. |
| Build | No GCC. `clang`/`clang++` = LLVM 20 (`/usr/local/bin` links), `cc`/`c++` -> clang-20. | Checked off-device, section 2. |
| Venv | `uv.lock` 19.7 -> 20.8: `six` removed; `nanobind`, `pyserial 3.5`, `tzdata` added; `pycryptodome 3.23 -> 4.2`, `python-dateutil 2.9 -> 4.0`, `pillow 12 -> 13`, `evdev 1.9 -> 2.0`; Python still 3.12; `pycapnp 2.1.0` and the comma-deps versions unchanged. | Overlay unchanged (section 2). |
| Partitions | xbl, abl, boot, system change; xbl_config, aop, devcfg same as 19.7. All A/B. System image is 2 GB. | Rollback is a slot switch while the other slot still holds 19.7 (section 6). |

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
- **C/C++ with clang-20 and `-Werror`**: every compile command of the host scons build (83 files, panda firmware
  excluded because it is built by arm-none-eabi-gcc) plus the 7 camerad files were run through clang 20.1.8
  `-fsyntax-only` with the larch64 warning flags (`-Wshadow`, `-Werror`), with and without `-D__TICI__`:
  **0 failures**. Limits: x86 target (not `-mcpu=cortex-a57`), the host's libstdc++ headers, and 3 generated files
  (`ekf_sym_pyx.cpp`, locationd `pose.cpp`/`car.cpp`) not checked. The real aarch64 build happens at first boot.
- `SConstruct` sets `CC=clang`/`CXX=clang++` on larch64; 20.8 provides both names. No change needed.

## 3. Design per area (stage 3 and 5)

### 3.1 Hardware layer (`system/hardware/tici/hardware.py`, `hardwared.py`, `lpa.py`) - commit `dbc26c1ea`

Port of the hardware parts of upstream `1a93104` ("modem.py") and upstream 1.0's `hardware.py`, **without** adding
openpilot's own modem process (AGNOS runs it).

- `get_modem_state()` reads `/dev/shm/modem`; `{}` when missing (base class returns `{}`).
- Network type: the lowest-metric default route (`/proc/net/route`): `wlan*` = wifi, `eth*` = ethernet; otherwise
  the modem state's `network_type` when `connected` (`nr`/`lte`/`utran`/`gsm`). With the hotspot up, wlan0 has no
  default route, so the type is LTE, as before.
- Metering on LTE: LTE is not an NM connection, so NM cannot answer. Webbing SIM -> metered; else the `GsmMetered`
  param (default "1"). **An unset param is metered and logged**, never cheap. WiFi metering still reads NM's
  device `Metered` (three-state handling unchanged).
- Strength (`signal_quality`), SIM info, IMEI, network info, modem version, temperatures and `wwanTx/wwanRx`
  (now ppp0 byte counters) come from the state file. `get_imei` raises until an IMEI is known (registration retries).
- `configure_modem()` and the eSIM prime `esim.nmconnection` are removed (modem.py configures the modem).
  `reboot_modem()` = `systemctl restart modem`. `restart_modem.sh` removed.
- `hardwared`: no ModemManager restarts. **Rule 2:** `report_modem_state()` logs an error when `/dev/shm/modem`
  goes missing and a warning when it returns (on change only).
- `lpa.py`: AT port `/dev/modem_at0`, every command under `/dev/shm/modem.lock`, no D-Bus fallback; a port that
  cannot open raises.

### 3.2 qcomgpsd - commit `354c04dc7`

- `at_cmd()` holds `/dev/shm/modem.lock` (as upstream 1.0), so its replies no longer interleave with modem.py's.
- **Lost: AGPS/XTRA assistance injection.** It used `mmcli --location-inject-assistance-data`. Upstream 1.0 removed it
  too, and its on-device tests were already skipped on AGNOS 17 ("XTRA injection via QMI needs debugging"), so it
  probably did not work on 19.7 either. qcomgpsd logs this once per start. Cold fixes can be slower.

### 3.3 Cellular settings UI - commit `ae25ba4e4`

`WifiManager.update_gsm_settings()` (it edited the NM `lte` profile) is removed, as upstream `1a93104` did. The
Settings > Network rows (roaming, APN, cellular metered) only write `GsmRoaming`, `GsmApn`, `GsmMetered`;
modem.py reconnects when APN or roaming change. Same on the mici layout.

### 3.4 Network arbiter (`network_arbiterd.py`, `lte_guard.py`) - commit `9553c7a12`

Unchanged, because they only ever used `nmcli` for WiFi: perpetual tethering, single-radio flip-back and the
autoconnect repair, priority networks, the cost ladder (netcosttier, three-state metered, KarlMoik metered,
Hannelore/Visitor), the manual pin, the geo-gate and home learning, the captive portal (Peak Visitor), the
link-usable check (`IP4-CONNECTIVITY` of wlan0).

Changed (the LTE side):

| Item | 19.7 | 20.8 (this branch) |
|---|---|---|
| PDN-throttle detection | NM journal `pdn-ipv4-call-throttled` | `journalctl -u modem --since -60s`: >= 3 `PPP fail` lines (modem.py's own give-up limit). An unreadable journal is logged. |
| Park / unpark | `mmcli --disable/--enable` + `nmcli con down/up lte` | `sudo systemctl stop/start modem`; a failed systemctl is logged as an error |
| LTE has IP | `ip addr show wwan0` | modem state `connected` with `ip_address` |
| `network2xnor_lte_signal` | `mmcli --signal-get` (+ operator from `mmcli -J`) | same event and fields from `/dev/shm/modem`: operator; rsrp/rsrq/rssi from `AT+QENG="servingcell"`; snr = QENG sinr/5 - 20 dB (EG25 manual, **unverified**); CSQ rssi when not LTE |

The pure `decide_lte_guard()` state machine is unchanged.

### 3.5 Other consumers (no code change needed)

- Uploader (metered rules, 50 MB/day metered budget, priority-network relax), athena, `curvedb_updated`
  (unmetered wait), `updated` (fetch on any link, logs the link) and the sidebar all read
  `deviceState.networkType/networkMetered`, which come from 3.1.
- Tailscale (`tailscale_pnw`) uses `HARDWARE.get_network_type()`; `/dev/net/tun` is 666 on 20.8.
- Tethering NAT (wifi_manager and the arbiter): the MASQUERADE rule matches the AP subnet, not an interface, so it
  works with `ppp0`. `ip_forward` handling unchanged.
- `location_servicesd` net log: the `iface` field now reads `ppp0` for LTE (was `wwan0`). Analysis scripts that
  filter on `wwan0` must accept `ppp0`.
- **IPv6 over the modem is gone**: modem.py dials IPv4 only and AGNOS firewalls cellular IPv6. The 2026-09 problem
  (map downloads leaving over LTE IPv6 while on WiFi) cannot happen on 20.8.
- `mapd_configd` downloads on any network (unchanged).

### 3.6 CPU / IRQ - commit `ba5e30a66`

Port of upstream `c089b82d9`: no `default_smp_affinity=f` write; msm_vidc and i2c_geni IRQs to core 2; sensord on
core 2 at RT 10 with its IRQ on core 2. No pnw daemon pins itself to cores 0-1. Not ported: upstream `d0800d005e`
(radard/plannerd core 5 -> 6; a UI-timing change, not AGNOS).

## 4. UI on 20.8 (stage 4)

Finding from the code, not from a device: **the 0.11.1 UI should draw on 20.8 without changes.**

- The overlay's raylib 5.5 (`_raylib_cffi...so`) needs `libGLESv2_adreno.so`, `libEGL_adreno.so`, `libgbm.so`,
  `libdrm.so.2` (`readelf -d`). 20.8 ships all four (`Dockerfile.agnos` keeps `libgbm.so` and the Adreno libs;
  `trim.sh` removes only Mesa's).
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
| AGNOS pin 20.8 + upgrade from 19.7 | done (`c341b2f94`) | flash, `/VERSION` |
| Overlay / build | unchanged; clang-20 + venv bumps checked | first-boot build log |
| LTE type, strength, metered, wwan counters | done, tested | deviceState fields |
| GsmApn / roaming / cellular-metered settings | done | change APN, watch reconnect |
| Arbiter: tethering, priority nets, cost ladder, pin, geo-gate, captive portal | unchanged code | each, section 6 |
| PDN-throttle guard | reworked (heuristic) | journal text, stop/start |
| LTE signal telemetry | reworked | event values vs a phone |
| Tethering NAT + DNS for clients | unchanged code | client TCP test |
| Tailscale | unchanged code | `tailscale status` on LTE and WiFi |
| Uploader / curvedb / updated metered rules | unchanged (deviceState) | metered flag on LTE, KarlMoik, iPhone |
| qcomgpsd | lock added | GPS fix time |
| AGPS injection | **lost** (logged) | - |
| eSIM LPA (`esim.py` list) | lock added | `esim.py` list |
| UI | expected to draw | screen |

## 6. On-device test plan

Do it parked, on **home WiFi (Hannelore, unmetered)**: the AGNOS download is large and the first boot rebuilds.
Keep a second way to reach the device (`ssh comma@comma-remote` over Tailscale and the LAN IP). Never on the
friends' channel.

### 6.0 Before

1. Record the state: `cat /VERSION` (19.7), `abctl --boot_slot`, `git -C /data/openpilot rev-parse HEAD`,
   `cat /data/params/d/GsmMetered /data/params/d/GsmApn /data/params/d/GsmRoaming` (note missing ones),
   `nmcli -t -f NAME,TYPE con show`, `sudo ls /data/etc/netplan/`.
2. Back up `/data/etc/netplan` and `/data/etc/NetworkManager` to `/data/pnw/backup-agnos19/` (root, keep modes).
3. `GsmMetered` must be `1` (LTE metered). If missing, set it: `echo -n 1 > /data/params/d/GsmMetered`.
4. Getting the branch to the device needs an owner decision (section 7.1).

### 6.1 Flash

1. Check out `agnos20pnw` in `/data/openpilot` (git, not a hot patch), `touch /tmp/booted`, reboot (gate:
   `selfdriveState.enabled == False`, checked in its own tool call).
2. `launch_chffrplus.sh` sees 19.7 != 20.8 and runs the 19.7 updater, which flashes the other slot and reboots.
3. Check: `cat /VERSION` = 20.8; `abctl --boot_slot` changed; `systemctl is-active modem magic comma`.

### 6.2 Checks per feature (record results in `drives/<date>/agnos20-bench/DRIVE_REPORT.md`)

1. **Build/boot**: `tmux capture-pane -pt comma -S -200` shows the build finished; manager procs up; no
   `UnknownKeyName`; `OVERLAY_BROKEN` absent. Count, do not `grep | head`.
2. **UI**: screen draws home, settings, onroad camera view (ignition on). If logo only: section 6.3.
3. **Modem state**: `cat /dev/shm/modem` (connected, ip_address, network_type, operator, extra). `ip -4 addr show
   ppp0`; `ip route` (ppp0 metric 1000, wlan0 600).
4. **deviceState**: `scripts/device-probe.sh msg deviceState`: networkType (wifi at home; cell4G with WiFi off),
   networkMetered (false on Hannelore, true on LTE), networkStrength, networkStats wwanTx/wwanRx increasing on LTE.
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
9. **Throttle guard**: `journalctl -u modem -o cat --since -10min | grep -c "PPP fail"`; confirm the text matches.
   A forced test (APN set to a wrong value makes pppd fail) shows "stopping modem.service", then a start after
   30 s. Reset `GsmApn` after.
10. **Uploads**: on LTE only the small logs go (50 MB/day budget), on Hannelore/iPhone all; `API_HOST` still the
    PNW gateway.
11. **Tailscale**: `tailscale status` online on WiFi and on LTE; SSH over `comma-remote` on LTE.
12. **GPS**: qcomgpsd log has the AGPS warning once; time to first fix after a cold boot (outside).
13. **eSIM**: `PYTHONPATH=/data/openpilot ... system/hardware/esim.py` lists profiles.
14. **Cars**: panda connects on the Lightning and the Tesla (Raven aux black panda over USB, 20.8 permissions);
    camerad, modeld, engage on a short drive. Core use: `cat /dev/cpusets/cgroup.procs` holds the openpilot procs.
15. **Data**: `/sys/class/net/ppp0/statistics/rx_bytes` over the first 30 min after boot (map re-download check).

### 6.3 Rollback to 19.7 (step by step)

The other slot keeps 19.7 until the next AGNOS flash. Order matters: **switch the code first**, else a 19.7 boot
with `agnos20pnw` checked out flashes 20.8 again.

A. Other slot still holds 19.7 (normal case):
1. `cd /data/openpilot && git checkout 3devpnw` (clean tree; `git status` empty).
2. Reboot (disengaged gate). `3devpnw`'s `launch_chffrplus.sh` sees 20.8 != 19.7 and runs
   `agnos.py --verify` on the 19.7 manifest; the other slot verifies, it swaps slots (no screen needed) and reboots.
3. If that does not happen: `sudo abctl --set_active <19.7 slot: 0 = _a, 1 = _b>` then `sudo reboot`.
4. Check `/VERSION` = 19.7, LTE through ModemManager (`mmcli -L`), uploads.

B. Other slot no longer holds 19.7 (a later flash overwrote it): from the `3devpnw` checkout, run without a
screen: `cd /data/openpilot && sudo system/hardware/tici/agnos.py --swap system/hardware/tici/agnos.json`
(`--swap` flashes the inactive slot until it verifies, then swaps; without a flag it only flashes), then
`sudo reboot`. 5-15 minutes on the comma logo is normal (BluePilot
`5f5103654` reports the old updater cannot draw on 20.x). Needs WiFi or LTE and SSH.

C. NetworkManager profiles: if a saved WiFi network is missing after a switch, restore from
`/data/pnw/backup-agnos19/` (`sudo cp -a`, then `sudo nmcli con reload`). Check with `sudo grep` (the netplan files
are root-only, an empty grep as `comma` means nothing).

## 7. Decisions for the owner

1. How the branch gets onto the device for the bench test (it is never pushed by the coding session): push
   `agnos20pnw` to origin as a non-channel branch, or a manual git fetch from the laptop.
2. The PDN-throttle guard is now a heuristic (>= 3 `PPP fail` in 60 s). Keep it, or turn the guard off on 20.8
   until a real throttle is seen in the journal.
3. AGPS: accept the loss (upstream did), or build XTRA injection over AT (`AT+QFUPL` + `AT+QGPSXTRADATA`),
   which cannot be tested off-device.
4. When this reaches a channel, add `system/hardware/tests/test_agnos20_modem_pnw.py|26` to `TEST_PATHS` in
   `scripts/check-channel-tip.sh` (the networkd test is in an existing path).
5. Independent of this branch: `3devpnw` itself still downgrades with an updater that may not draw if a recovery
   reflash ever puts 20.x on the device (analysis section 4 item 3).

## 8. Not verified (off-device limits)

UI drawing; the aarch64 clang-20 build; modeld/camerad/pandad on 20.8 (incl. the Raven black panda);
`iptables-legacy` present on 20.8 (expected from `iptables-persistent`); NM shared-mode DNS for tethering clients;
Tailscale through the 20.8 firewall; the QENG field order and SINR scale; the exact modem.py journal text on the
device; `GsmMetered`'s live value; the `abctl` Python rewrite's slot switch on this device; LTE data used by the
first boot.
