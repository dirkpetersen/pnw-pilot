---
updated: 2026-12-24
status: current
---

# radarvision2pnw: a faulted radar falls back to vision-only leads

Owner request 2026-12-20. No toggle: this is the default behaviour. radard falls back on every car with a radar; the
UI line and the ces_events record are only shown with openpilot longitudinal (with stock ACC the car's own
radar does the following, so "vision only" would be false).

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
| `radarFault`, `radarUnavailableTemporary` or `wrongConfig` (and no `canError`) | **vision-only**: radar tracks are ignored for lead selection, the radarless path (`get_RadarState_from_vision` + `VisionLeadFilter`) supplies the leads; each lead has `radar=False`. `radarState` stays **valid** | no alert, no disengage, engagement allowed. The `radarFault` / `radarTempUnavailable` events are no longer raised (owner 2026-12-20: the white bottom alert "Radar Blocked/Unavailable: Vision-only Following" repeated the box line); their events.py entries stay, information only | `RADAR: VISION ONLY` (orange), also when the CES box is off or hidden |
| `canError` (with or without other flags) | radar tracks (unchanged); `radarState` invalid as before | `canError`: disengages, as before | nothing |
| radar healthy again | vision-only stays until `RADAR_RECOVER_S` = 2 s of continuous healthy reports, then radar tracks again (a flap restarts the 2 s; `canError` during an episode does not count as healthy) | no alert | line stays for the whole debounced episode |

radard publishes its debounced state as `radarStatePnw` (`custom.RadarStatePnw`: `visionOnly`, `reasons`; the
CustomReserved13 slot, log.capnp `Event` @139) beside every `radarState`. selfdrived and the UI read it through
`vision_only_state()`; if `radarStatePnw` is not alive while `radarState` is, they fall back to the raw radar flags
(without the hold) and log that once.

**Validity.** `card.py` marks `liveTracks` invalid on ANY radar error. radard used `sm.all_checks()`, so a radar fault
made `radarState` and `longitudinalPlan` invalid, which is `commIssue` (soft disable) and no lead chevron in the UI. radard
now ignores the `liveTracks` valid flag only when the error is a fallback reason; `canError` still invalidates
`radarState` exactly as before.

**Tracks.** While the radar reports a fault, its points do not enter the `Track` Kalman filters: the tracks are dropped
and start fresh from the first healthy report, so they warm up on clean data during the 2 s hold.

The predicate is one function, `radar_fallback_reasons()` in `selfdrive/controls/radard.py`, used by radard, selfdrived
(telemetry) and the UI. `wrongConfig` is included because selfdrived has always mapped it to `radarFault`, so making that
event non-disengaging without also dropping the tracks would have followed a misconfigured radar.

### What it does NOT change

- The planner's `radar_expected` (only used by the stop-and-go hand-off, `stopgo_pnw.py`) stays
  `not CP.radarUnavailable`. While vision-only every lead has `radar=False`, so the hand-off refuses (`noRadar`) and the
  e2e stop stays authoritative. That is the conservative side: a vision-only lead in snow does not get to drive the
  launch decision at a stop. (The design asked to treat this state like `radar_expected=False`; that would have loosened
  this gate exactly when the sensors are worst, so it was not done.)
- `CP.radarUnavailable` is never changed at runtime.
- Panda safety: untouched.
- A dead `radarState` is still `commIssue` (selfdrived), never read as a healthy radar.

## The truck's own lead object (truckradar2pnw, 2026-12-24)

F-150 Lightning with openpilot longitudinal only (`PnwVehicle.truck_radar`); opt-out toggle `DisableTruckRadar`, read at 1 Hz.
Ford's camera sends one lead object at 20 Hz (`Steer_Assist_Data`, 0x3D7), made with the front radar.
`opendbc/car/ford/lead_object_pnw.py` gives it to radard as one `liveTracks` point. `CP.radarUnavailable` stays True: False
would switch on openpilot longitudinal without Alpha Long.

- `radarState` stays camera only, exactly as without this feature. radard puts the two leads with Ford's object in
  `radarStatePnw.truckLeads`; only plannerd reads them.
- The object is used only for a lead that the camera also sees (`is_camera_lead()` in radard: same place, not the car beyond
  it, not a standing thing for a moving lead). It never makes a lead alone. In every other case the camera lead is used in the
  same tick.
- `TruckLead` adds a slow offset (1 s): a new object starts at the camera lead, then only the part "camera reads nearer or
  slower" stays. The camera reads the lead slower on average; without this the truck would follow closer than today.
- The planner solves a second plan on these leads (`TruckRadarPlan`). The camera-only plan is solved first and does not know
  about it. The output is the calmer radar plan while the camera-only plan asks for less than 0.1 m/s2 of braking, and never above
  the camera-only plan from 0.4 m/s2 on (`CAMERA_WINS`). So the truck radar takes out the small brake dips; it cannot make firm
  braking later or weaker, and it cannot remove a false firm brake of the camera. Stop decision and FCW stay with the camera plan.
- A missing message (0.2 s) is one `liveTracks` point with `measured = False` (radard drops it), not a radar error: no alert, no disengage, one log line.
- `radarStatePnw.truckRadar` says what happens: `used`, `noObject`, `notCamera`, `lost`, `off`. The toggle row shows it and
  `ces_events.jsonl` has it as `tRad`.

## Logging (Rule 2)

- radard: `cloudlog.event("radar_vision_fallback", on=True, reasons=[...], error=True)` on entry and
  `on=False, duration_s=...` on exit (this is the exact vision-only window, including the 2 s hold).
- selfdrived: a `cloudlog.warning` plus one `ces_events.jsonl` record per debounced edge (enter / leave vision-only):
  `{"ev":"alert","name":"radarVisionOnly","phase":"start"|"end","radarErr":[...],"otherEvents":[...]}`.
  A radar that flaps inside the 2 s hold makes no extra records.

## Verify on a drive

1. In snow or with the radar covered, `RADAR: VISION ONLY` appears in the lower-right box (no white bottom alert) and
   openpilot stays engaged.
2. `ces_events.jsonl`: one `radarVisionOnly` start and one end per episode, not a stream. No `commIssue` in the rlog.
3. rlog: `radarState.leadOne.radar == False` and `radarTrackId == -1` during the episode; `radarErrors.radarFault` true.
4. Following distance and braking to a slowing lead still look sane on vision only (watch the first lead change).
5. After the radar clears, `leadOne.radar` returns to True about 2 s later, with no braking blip.
6. The lead chevron stays on screen while vision-only.

## Open risks

- **Vision in snow.** The camera can be impaired by the same snow. Vision-only following has no second sensor to catch a
  model miss. The driver is the backstop; the box line says so.
- **Tesla's own behaviour is unknown here.** On the Raven `pcmCruise=True`: if the car's own cruise cancels because its
  radar is blocked, openpilot disengages through the cruise state regardless of this change. Not measured yet.
- **A flapping radar keeps radard vision-only** as long as it flaps (each fault restarts the 2 s hold). That is on
  purpose; the UI line stays up the whole time.
- **No chime, no banner.** Nothing sounds (a flapping `sensorBlocked` would re-chime every time it returns), and since
  2026-12-20 there is no white bottom alert. The driver sees only the orange box line; it is drawn in every box state
  (CES off, hidden, other button mode, standstill card, NO-SIGNAL alarm).
