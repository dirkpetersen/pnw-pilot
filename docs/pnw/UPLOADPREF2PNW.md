# uploadpref2pnw: drive files go only over a preferred Wi-Fi (2026-12-26)

**Rule (owner, 2026-12-26):** only a Wi-Fi network in the list of preferred networks (`TetheringPriorityNetworks`) may upload.
Every other link counts as metered, whatever NetworkManager says about its cost, driving or parked. This replaces
`uploadanywifi2pnw` (2026-09-05, "any unmetered Wi-Fi") and the hotspot approval of 2026-09-13.

**Why:** the owner took the phone out of the list. NetworkManager had it as "not metered", so the comma still sent 20 Mbit/s of
video over it while driving.

## The one decision

`uploader.upload_pause_reason(network_type, at_home)`: `None` = drive files may go, else `not_wifi` or `not_preferred_wifi`.
`at_home` is the param `OnPriorityNetwork`.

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
| athena upload queue (files asked for from the web app) | same rule; a file asked for with `allow_cellular` still goes on every link |
| athena swaglog forward | same rule, pause reason `not_preferred_wifi` |
| ces_events, curvedb_obs, net_events, boot logs | sent by the uploader: the 50 MB column above |
| athena stats and remote commands, police and charger requests | small requests, no drive files: not changed |
| software update, maps, curve table | downloads: not changed. The curve table keeps `effective_metered` |

## What the owner sees

- Settings, Firehose: `INACTIVE: waits for a preferred Wi-Fi (one not marked as metered)`. A failed check shows
  `UNKNOWN: status check failed`, not `ACTIVE`.
- Not in `LastUploadError`: that is the red `UP ERR` line on the road view, and waiting is the normal state on the road.
- swaglog: one `upload_gate` event per change, with the reason, the network type and the metered bit.

## Limits

- `OnPriorityNetwork` is written every 20 s. A direct change from a preferred Wi-Fi to another Wi-Fi can send files until the next
  poll. If the loop of `network_arbiterd` fails on each pass, a stale 1 stays. A crash is restarted by the manager.
- Storage: the deleter is not changed and does not read this gate. Waiting files are not marked as uploaded. When space is short
  (less than 10 % or 5 GB free) it deletes uploaded segments first, then the HD video of the oldest waiting segments, then whole
  waiting segments. The loss shows as an offroad alert and a `deleterLoss` record.

Tests: `test_uploader.py` (`TestUploadGate`, `test_other_wifi_uploads_nothing_until_a_preferred_one`), `test_athenad.py`,
`selfdrive/ui/tests/test_uploadpref_status.py`.
