---
updated: 2026-12-20
status: current
---

# radarvision2pnw: a faulted radar falls back to vision-only leads

Owner request 2026-12-20. No toggle: this is the default behaviour on every car with a radar.

## Why

Tesla drive 2026-12-20 (route `0000045a`, Model S Raven, openpilot longitudinal): in snow, 152 s in, the Continental
radar set `RadarStatus.sensorBlocked=1`. opendbc maps that to `RadarData.errors.radarFault`. selfdrived turned it into
the `radarFault` event, which was SOFT_DISABLE + NO_ENTRY ("Radar Error: Restart the Car"). Result: TAKE CONTROL, then
openpilot was unavailable for the rest of the drive. `canError` was false and `radarState` kept arriving at full rate:
only the radar's own view of the road was impaired.

## Behaviour

| Radar reports | radard leads | selfdrived | UI (lower-right box) |
|---|---|---|---|
| healthy | radar tracks matched to the model leads (as before) | nothing | nothing |
| `radarFault`, `radarUnavailableTemporary` or `wrongConfig` (and no `canError`) | **vision-only**: radar tracks are ignored for lead selection, the radarless path (`get_RadarState_from_vision` + `VisionLeadFilter`) supplies the leads; each lead has `radar=False` | `radarFault` / `radarTempUnavailable` is now an information alert (PERMANENT, small, LOWEST priority, no sound): "Radar Blocked: Vision-only Following" / "Radar Unavailable: Vision-only Following". No disengage, engagement allowed | `RADAR: VISION ONLY` (orange), also when the CES box is off or hidden |
| `canError` (with or without other flags) | radar tracks (unchanged) | `canError`: disengages, as before | nothing |
| radar healthy again | vision-only stays for `RADAR_RECOVER_S` = 2 s of continuous healthy reports, then radar tracks again (a flap restarts the 2 s) | alert clears at once | line clears at once |

The predicate is one function, `radar_fallback_reasons()` in `selfdrive/controls/radard.py`, used by radard, selfdrived
(telemetry) and the UI. `wrongConfig` is included because selfdrived has always mapped it to `radarFault`, so making that
event non-disengaging without also dropping the tracks would have followed a misconfigured radar.

The radar tracks keep updating while vision-only, so they are warm when the radar recovers.

### What it does NOT change

- The planner's `radar_expected` (only used by the stop-and-go hand-off, `stopgo_pnw.py`) stays
  `not CP.radarUnavailable`. While vision-only every lead has `radar=False`, so the hand-off refuses (`noRadar`) and the
  e2e stop stays authoritative. That is the conservative side: a vision-only lead in snow does not get to drive the
  launch decision at a stop. (The design asked to treat this state like `radar_expected=False`; that would have loosened
  this gate exactly when the sensors are worst, so it was not done.)
- `CP.radarUnavailable` is never changed at runtime.
- Panda safety: untouched.
- A dead `radarState` is still `commIssue` (selfdrived), never read as a healthy radar.

## Logging (Rule 2)

- radard: `cloudlog.event("radar_vision_fallback", on=True, reasons=[...], error=True)` on entry and
  `on=False, duration_s=...` on exit (this is the exact vision-only window, including the 2 s hold).
- selfdrived: a `cloudlog.warning` plus one `ces_events.jsonl` record per raw radar edge:
  `{"ev":"alert","name":"radarVisionOnly","phase":"start"|"end","radarErr":[...],"otherEvents":[...]}`.
  The `end` record is the raw radar flag clearing; radard switches back 2 s later.

## Verify on a drive

1. In snow or with the radar covered, the alert and `RADAR: VISION ONLY` appear and openpilot stays engaged.
2. `ces_events.jsonl`: one `radarVisionOnly` start and one end per episode, not a stream (a flapping sensor gives one
   pair per flap).
3. rlog: `radarState.leadOne.radar == False` and `radarTrackId == -1` during the episode; `radarErrors.radarFault` true.
4. Following distance and braking to a slowing lead still look sane on vision only (watch the first lead change).
5. After the radar clears, `leadOne.radar` returns to True about 2 s later.

## Open risks

- **Vision in snow.** The camera can be impaired by the same snow. Vision-only following has no second sensor to catch a
  model miss. The driver is the backstop; the alert says so.
- **Tesla's own behaviour is unknown here.** On the Raven `pcmCruise=True`: if the car's own cruise cancels because its
  radar is blocked, openpilot disengages through the cruise state regardless of this change. Not measured yet.
- **No chime.** The alert is silent on purpose (a flapping `sensorBlocked` would re-chime every time it returns). The
  driver sees the banner and the box line.
