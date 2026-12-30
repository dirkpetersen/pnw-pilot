# uploadpref2pnw: drive files go only over a preferred Wi-Fi (2026-12-26)

**Rule (owner, 2026-12-26):** only a Wi-Fi network in the list of preferred networks (`TetheringPriorityNetworks`) may upload.
Every other link counts as metered, whatever NetworkManager says about its cost, driving or parked. This replaces
`uploadanywifi2pnw` (2026-09-05, "any unmetered Wi-Fi") and the hotspot approval of 2026-09-13.

**Why:** the owner took the phone out of the list. NetworkManager had it as "not metered", so the comma still sent 20 Mbit/s of
video over it while driving.

## The switch comes first (`uploadsdefault3pnw`, owner 2026-12-30)

Uploads run by default on every install. `uploader.uploads_on(params)` reads `DisableUploads` (default `"0"`, row "Disable Uploads"). ON = nothing of the
user is sent, on any link. Not set = the default, uploads run. A read that fails = nothing is sent until it works again. Each change is logged once.
`UploadLink.pause_reason()` returns `uploads_off` before it looks at the link. This reverses `uploadoptin3pnw` (2026-12-28, `UploadMyDrives`, default off).

| Path | With uploads off |
|---|---|
| Uploader: drive files, `boot/`, `crash/`, the pnw log archives, the locator ping (it carries the LAN address) | the main loop does not reach them; it counts the waiting files every 5 min (`UploadsWaiting`, shown in the row, and a log line when the number changes) |
| athenad: files that connect asks for, `allow_cellular` too | refused with the reason; files already in the queue are held |
| athenad: swaglog forward | paused, `forward_paused` with `uploads_off` |
| `curvedb_updated`: the report about this device | not sent; the curve table still installs |
| Deleter | same order; the alert "Drive data lost" is not shown when the setting is a clear 0; the log line and the `deleterLoss` record stay |

**Not gated**: with the PNW backend the registration (`v2/pilotauth`: IMEI, serial, public key) goes to comma, because the PNW gateway has no such route; with
Konik and Custom it goes to that server. These still talk to the server of Connect Backend: pairing and prime state,
notifications, firehose statistics, the pointer of the curve table, and navigation (`v1/nav`, position and destination, only with `NavigationEnabled`).
The police proxy is on the same gateway with an own fixed address: position and device id. `ATHENA_HOST` is comma's server with the PNW backend; the live connection stays, so
`getMessage`, `listDataDirectory`, clips and the live stream still answer a paired user.

**No migration.** `UploadMyDrives` is not a key any more and its file is deleted at the next manager start. A device with `UploadMyDrives=1` keeps uploading. A
device with 0 starts to upload: the manager had written that 0 as the default, so it does not say what the user chose. He must turn Disable Uploads ON.

## A server that refuses the device (401)

The PNW gateway accepts only enrolled devices: the device id must be in its allow list, and the token must be signed with the key that is stored for it. Another
device gets 401 on `upload_url`, before any file data is sent. The request itself has the device id, the file name and the address in the local network.

- The file is NOT marked as uploaded and is not tried again for 15 minutes. The wait between two files doubles after each failure, up to 120 to 240 s.
- `LastUploadError` = `HTTP 401`: the row says "uploads on, server refused (HTTP 401)" and the debug box on the road view says UP ERR, until a file goes through
  or the comma starts again. A new error takes its place.
- The files stay until the disk is full. Then the deleter removes the oldest and shows "Drive data lost". Disable Uploads ON, or another server, ends that.

## The one decision

`uploader.upload_pause_reason(network_type, at_home)`: `None` = drive files may go, else `not_wifi` or `not_preferred_wifi`.
`at_home` is the param `OnPriorityNetwork`.

`uploader.UploadLink` asks it with fresh inputs, for the uploader, the athena queue and the swaglog forward:

- The link type is read from the default route at that moment, not from `deviceState`.
- `link_settling`: when the Wi-Fi address changed while `OnPriorityNetwork` stayed at 1, drive files wait 90 s, because the param can
  still describe the network before. There is no wait once the param was seen at 0, so none on arrival at home, and none after a
  short drop to mobile data and back to the same address. The small device logs wait too, so home does not use the metered budget.
  Cost: 90 s once when the uploader or athenad starts with the param already at 1, and on a change between two preferred networks.
  When no address could be read since the start, drive files wait until one is read, and then 90 s. A failed read is logged once per
  change (`upload_link_address`). After the first address a failed read does not stop uploads.
- A running drive file checks the link once per second and stops when it is lost (`upload_stopped` in the log). That is not a failed
  upload: no 15 minute wait. The loop starts again after 5 s, with pass 1. Small device logs are not stopped.
- While the link holds files, or there is no network, the uploader looks again after 5 to 10 s, also offroad (it was 60 to 120 s).
  Cost: more wake-ups while parked away from home, also when nothing waits.
- Pass 2 runs only when pass 1 was allowed and found nothing in the same loop, and after a new look at the link.

| Link | Drive files | Small device logs |
|---|---|---|
| Preferred Wi-Fi, not explicitly marked as metered | yes | yes, no cap |
| Preferred Wi-Fi, marked as metered by the owner | no (as before) | 50 MB per Pacific day |
| Any other Wi-Fi, metered or not | **no (new)** | 50 MB per Pacific day |
| Mobile data, metered | no (as before) | 50 MB per Pacific day |
| Mobile data, "not metered" | **no (new; qlog and qcamera went before)** | 50 MB per Pacific day |

The locator ping (about 1 KB in 5 minutes) goes on every link.

## Other senders

| Sender | Now |
|---|---|
| athena upload queue (files asked for from the web app) | same rule (the metered bit of NetworkManager plays no role); one `athena.upload_handler.hold` line per change; a file asked for with `allow_cellular` still goes on every link |
| athena swaglog forward | same rule |
| ces_events, curvedb_obs, net_events, boot logs | sent by the uploader: the 50 MB column above |
| athena stats and remote commands, police and charger requests | small requests, no drive files: not changed |
| software update, maps, curve table | downloads: not changed. The curve table keeps `effective_metered` |

## What the owner sees

- Settings, Firehose: `INACTIVE: waits for a preferred Wi-Fi (one not marked as metered)`. A failed check shows
  `UNKNOWN: status check failed`, not `ACTIVE`.
- Not in `LastUploadError`: that is the red `UP ERR` line on the road view, and waiting is the normal state on the road.
- swaglog: one `upload_gate` event per change, with the reason, the network type and the metered bit.

## Limits

- `OnPriorityNetwork` is checked every 20 s, before the Wi-Fi scan. It falls to 0 when nmcli gives no answer, when the metered mark could not be read since
  the start, when a pass of the `network_arbiterd` loop fails (it stays 0 while each pass fails), when the process exits, and before the arbiter itself
  leaves a preferred network.
- What can still leak, at 20 Mbit/s (2.5 MB/s):
  - Direct change from home to another Wi-Fi: nothing new starts. If both networks give the comma the SAME address, the change is not
    seen: until the next poll, about 50 MB.
  - Home for only a few seconds, then another Wi-Fi within the same arbiter pass: the 1 is new but already wrong, about 50 MB.
  - The owner takes the network he is on out of the list, or marks it as metered: until the next poll plus 1 s, about 50 MB.
  - Wi-Fi to mobile data: at most 1 s of the running file, about 2.5 MB.
  - `network_arbiterd` hangs or is slow (more than four nmcli timeouts in a row) for more than 90 s, or is killed and not started again: not limited until it runs again.
- A preferred network whose NetworkManager profile was not made in the openpilot settings (the name does not start with
  `openpilot connection`) is not recognised as preferred, so it does not upload.
- The settings row does not know `link_settling`: it can show `ACTIVE` in the 90 s before the first file.
- athena: the written queue has the items in work too, so a restart sends a file that was nearly done once more.
- Storage: the deleter is not changed and does not read this gate. Waiting files are not marked as uploaded. When space is short
  (less than 10 % or 5 GB free) it deletes uploaded segments first, then the HD video of the oldest waiting segments, then whole
  waiting segments. The loss shows as an offroad alert and a `deleterLoss` record.

Tests: `test_uploader.py` (`TestUploadGate`, `TestUploadLink`, `TestRunningUpload`, `test_other_wifi_uploads_nothing_until_a_preferred_one`), `test_athenad.py`,
`test_network_arbiter_sequences.py` (`TestOnPriorityNetworkMeaning`), `selfdrive/ui/tests/test_uploadpref_status.py`.
