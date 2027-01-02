---
updated: 2027-01-01
status: current. Shadow, not driven yet
---

# bigcurve3pnw: the curve speed from the big model's path

The default is **shadow**: it computes and logs, and changes no speed.

## Why

While the big model (Jetlink) drives, `modelV2` still holds the small model's path (`JLSWITCH2PNW.md`). So VTSC braked for the curve that the small model saw.
comma, BluePilot and zoompilot (read 2027-01-01) do not have this problem: they run one model at a time, and it fills all of `modelV2`.

## How

- `jetlink_shadowd` puts the big model's turn rate, speed and distance at all 33 `T_IDXS` into its answer (`customReserved7` @3 to @5, 408 bytes more, not logged).
  modeld's part of the message is as it was.
- plannerd reads it (ignored in its checks: when it is missing, the plan stays valid). `big_path()` takes the path only when `customReserved6` says that the big model drives **this**
  frame, the answer is at most 4 frames (0.2 s) old, and 3 x 33 numbers are finite and possible. 4 frames is the age up to which modeld lets that model drive.
  The distances and times are moved by the age.
- The path goes through the same code as the small one's: sharpest point up to 8 s ahead, `brake_cap_for_apex`, all limits and the release rule.
- **When the big model is lost in a curve**, its last curve stays and comes nearer with the distance driven, until its apex. The small model's curve takes over when it asks for a lower speed.
- Everything else of VTSC is unchanged: map, curve database, gentle curve rule, penalties.

## The switch

`/data/pnw/curve.json`, top level, for every car, read again within 1 s of a change:

```json
{"vtsc_big_path": "shadow"}
```

| Value | Effect |
|---|---|
| `off` | nothing is computed |
| `shadow` (default, also without the file) | both speeds are computed and logged, the small model decides |
| `act` | the big model's curve decides while that model drives |

A wrong value or a file that cannot be read: `shadow`, with an error in the log.

## The log

| `vtscState` | `ces_events` | Meaning |
|---|---|---|
| `visionActs` | `bigMode` | `act`; or the mode |
| `visionSource` | `bigSrc` | whose curve counts, in shadow: would count. `small`, `big`, `hold` (the last one of the big model after a loss), empty = off |
| `visionWhy` | `bigWhy` | why not the big model: `noJetlink`, `sourceUnknown`, `smallDrives`, `noAnswer`, `dropped`, `late`, `short`, `implausible`, `error`. Empty: it is used |
| `capSmall`, `capBig` | the same | m/s, what each curve allows now, before penalties, limits and rates. NaN / null: no curve |
| `bigAge` | the same | s, age of the answer |
| | `bigK`, `bigD`, `bigV` | the big model's curve: 1/m, m, m/s |

`customReserved15.bigRate` is new: the big model's turn rate, with `bigX`. VTSC makes the curve from it, and older logs do not have it. A change of the source is
written to the log at most once in 10 s; `vtscState` has every frame.

## What the recordings show

The real VTSC with the map off, on recorded speed (open loop): 26 freeway curves (10 minutes, up to 2.3 m/s²) and 8 city curves. Old logs have no turn rate of the big model. It was
derived from its path with 1 s chords. That derivation is not exact, and for the small model it gives more slowdowns than its real turn rate. So the fair comparison is
**derived against derived**.

| big against small, both derived, 8 s | earlier | same (0.3 s) | later | mean |
|---|---|---|---|---|
| freeway, cap 0.3 m/s under the set speed, `A_LAT_TARGET` 2.5 | 5 | 20 | 1 | 0.3 s earlier |
| freeway, cap 1 m/s under it, with 1.25 (so that these curves brake at all) | 7 | 18 | 1 | 0.6 s earlier |
| city, 0.3 m/s, 2.5 | 2 | 5 | 1 | 0.3 s earlier |

| slowdown over 0.3 m/s with no curve over 0.6 m/s² in the next 11 s | small, real rate | small, derived | big, derived | big, 9.5 s |
|---|---|---|---|---|
| freeway, of 135 s straight | 1.3 s | 3.8 s | 4.0 s | 4.9 s |
| city, of 888 s | 69 s | 199 s | 219 s | 255 s |

- With the real tune no freeway curve asked for more than the 0.5 m/s cut, with either model.
- **Look-ahead stays 8 s.** 9.5 s gave the 0.5 m/s cut up to 1.4 s earlier, no lower speed on the freeway, and more needless slowdowns. At 70 mph a curve 9.5 s ahead only
  binds when its safe speed is under about 47 mph, and none was that sharp.
- At the same point 6 to 8 s ahead the big path had fewer false curves than the small one (0 to 0.8 % of straight frames, against 0.6 to 3.1 % with the small one's real
  turn rate; the frames overlap, so these are few separate events), which is why it is worth a shadow drive.
- A loss in the middle of 7 curves: the cap never rose before the normal release.

Not shown: curves at speed that need real braking, night, rain, closed loop, the big model's own turn rate.

## Before `act`

One or more drives in shadow with the big model driving and sharper curves. Compare `capBig` with `capSmall` at each curve, and the seconds where only `capBig` brakes and no curve comes.
