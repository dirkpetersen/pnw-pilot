---
updated: 2027-01-01
status: current. In use since bigdrive3pnw, not driven yet
---

# bigcurve3pnw: the curve speed from both driving models

**While the big model (Jetlink) drives, both models look for the curve, and the one that asks for the lower speed counts** (owner, 2027-01-01: braking is the one thing where the small model has a say). There is
no switch: `vtsc_big_path` in `curve.json` (`off`, `shadow`, `act`) is gone and is ignored when a file still has it. `DisableJetlink` ends it.

## How

- `modelV2` is the big model's, so VTSC reads its path as it reads every model's. The small model's path comes beside it: modeld puts turn rate, speed and distance at all 33 `T_IDXS` into `customReserved6`, which goes out right before each `modelV2`
  (not logged).
- plannerd reads it (ignored in its checks: when it is missing, the plan stays valid). `small_path()` takes it only with the same frame number as `modelV2`.
- Each path goes through the same code: sharpest point up to 8 s ahead, `brake_cap_for_apex`. Then the lower speed, and all limits, rates and the release rule after that.
- **A model that is lost in a curve, or for one frame, keeps its last curve.** The distance to the apex goes down as the car drives. The curve ends at its apex, after 10 s (`CURVE_HELD_S`, for a car that crawls), when that model is back, or
  with cruise off. So a change of the model is never a step up, and the other model may ask for less at any time. For at most 10 s after a loss the car is so not exactly as without Jetlink, but only slower.
- An error in this code: what was seen last counts beside `modelV2`'s own curve, with an error in the log.
- **Without the big model nothing is different**, to the last number (test).
- Everything else of VTSC is unchanged: map, curve database, gentle curve rule, penalties.

The same rule elsewhere: CES takes the larger lateral acceleration of the two paths, ICBM (the Lightning with stock cruise) the sharper curvature and the shorter view, and `CurveSpeed` (cars without VTSC) slows when either path does.

## The log

| `vtscState` | `ces_events` | Meaning |
|---|---|---|
| `visionActs` | | the big model has a say: it drives, or its last curve is still held |
| `visionSource` | `bigSrc` | whose curve counts: `small`, `big`, `hold` (the last one of a model that is out), empty = off |
| `visionWhy` | `bigWhy` | why the small model's path does not stand beside the big one's: `smallDrives` (the big one is out), `noSmall`, `sourceUnknown`, `short`, `error`. Empty: both count |
| `capSmall`, `capBig` | the same | m/s, what each curve allows now, before penalties, limits and rates. NaN / null: no curve |
| | `bigK`, `bigD`, `bigV` | the big model's curve: 1/m, m, m/s. `visK`, `visD`, `visV` are the curve that counts |

`bigAge` and `bigMode` are not written any more. A change of the source is written to the log at most once in 10 s; `vtscState` has every frame.

## What the recordings show

From the shadow version of the same day. The real VTSC with the map off, on recorded speed (open loop): 26 freeway curves (10 minutes, up to 2.3 m/s²) and 8 city curves. Old logs have no turn rate of the big model. It was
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
  turn rate; the frames overlap, so these are few separate events).
- A loss in the middle of 7 curves: the cap never rose before the normal release.

Not shown: curves at speed that need real braking, night, rain, closed loop, the big model's own turn rate.

## On the road

Look at `capBig` and `capSmall` at each curve, and at the seconds where only one of them brakes and no curve comes: the lower one of two also takes the false curves of both.
