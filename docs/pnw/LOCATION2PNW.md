---
updated: 2026-12-01          # git-derived; bump when you edit this file
status: unreviewed     # current | drifted | superseded | unreviewed
---

# LOCATION2PNW.md — "Happening Ahead" location services (display-only)

**Branch:** `location2pnw` (off `4devpnw`). **Spec:** `~/gh/comma/other/waze-test/LOCATION_SERVICES_DESIGN.md`.
**Status:** v1 **code built + Gemini-reviewed (gemini-pro-latest) + geo unit-tested**; **NOT merged, NOT
deployed.** Display-only, panda-safe — never touches control/safety, never blocks engagement.

One daemon merges three "what's ahead on the highway" sources into one lower-left overlay:
**police** (live Waze proxy), **rest areas** (static), **EV fast chargers** (static).

## What was built (v1 code — design §8 items 1–3)

| File | Role |
|------|------|
| `system/mapd/mapd_configd.py` | **bridge extended** — publishes `RoadName`/`WayRef`/`RoadContext` to `/dev/shm` (no new msgq sub) |
| `common/params_keys.h` | `LocationServicesEnabled` (BOOL **default ON**), `LocationServices` (mem JSON), `WayRef`/`RoadContext` (mem) |
| `system/location_services/geo.py` | **pure** geometry: haversine/bearing + along-track/perp projection onto the mapd path + forward-cone fallback; "behind = None" |
| `system/location_services/location_servicesd.py` | the daemon: 3 isolated updaters (police network **thread**, static rest, static EV), merge → publish `LocationServices` |
| `system/location_services/tests/test_geo.py` | 8 geo unit tests (all pass standalone) |
| `selfdrive/ui/onroad/location_services_status.py` | lower-left "HAPPENING AHEAD" overlay (mirrors `ces_status.py`) |
| `selfdrive/ui/onroad/augmented_road_view.py` | instantiate + render the overlay |
| `system/manager/process_config.py` | `PythonProcess("location_servicesd", …, always_run, enabled=TICI)` |
| `selfdrive/selfdrived/selfdrived.py` | added to `NON_ESSENTIAL_PROCS` → **never blocks engagement** |

## Decisions honored (design §0/§5/§7)
- Master toggle **default ON**; police **polls always** (any connection); a failed poll shows **"—"/no-data**,
  never a false **"Clear"**. EV qualifies within **1 mi perpendicular**; kW/network from the local file.
- **Police direction hint only when Waze gives a real reporter-heading (`magvar`); else silent.** The tested
  RapidAPI proxy nulls `magvar`, so today the hint never shows — by design.
- **HARD RULE upheld:** the police network poll runs in its **own thread** (backoff + defensive parse); the
  static rest/EV lines update every tick regardless — a hung/403 poll can never blank the overlay.

## Deviations / choices (flagged for the user)
1. **API key IS shipped in-distribution (user-approved 2026-06-28, testing phase).** `DEFAULT_PROXY` in
   `location_servicesd.py` carries the RapidAPI key/host/url so police polling works out of the box; a
   **`/data/pnw/location/police_proxy.json`** file, if present, OVERRIDES it (picked up on daemon restart).
   It's a rotatable third-party proxy key, not a device/account secret. Longer term → override-file-only.
2. **Plain text labels, not emoji** (👮/🛏/⚡) — the openpilot Inter font has no emoji glyphs (would render as
   tofu). Swap to an icon atlas later if pictograms are wanted.

## Gemini review (gemini-pro-latest) — NEEDS CHANGES → fixed
- ✅ Confirmed: thread isolation correct (no race), geometry correct, defensive parsing robust, freeway gate +
  nodata-vs-clear correct, NON_ESSENTIAL (won't block engagement), key not leaked, Ratekeeper paces when off.
- 🔴 **Bug #1 (fixed):** the staleness check ran *after* nearest-ahead, so a near-but-ancient report could mask
  a fresh one further ahead → false "Clear". Now stale reports are filtered **before** nearest-ahead.
- ⚪ Bugs #2/#3 (MapTargetVelocities/LocationServices "remain bytes") were **false positives** — verified on the
  live device that JSON-typed params auto-deserialize (`get()` returns list/dict, like the live `CESStatus`).

## Remaining for deploy (design §8 items 4–5 — NOT done)
- Stage static data to **`/data/pnw/location/`** (`chargers/ev_dc_fast.geojson` from `other/places/ev-stations/`,
  `rest_areas/*.json` from `other/places/`) — persistent `/data`, not the wiped overlay.
- Drop `police_proxy.json` (if police polling is wanted).
- On-device deploy per **CLAUDE.md "On-device PUSH / DEPLOY"** (rebuild `params_pyx.so` for the 2 new params;
  `touch /tmp/booted` before restart; remove `finalized` + Pause Updates). Verify lower-left overlay + no crash.

## Open verification (design §9)
OpenWeb Ninja proxy `magvar`?; mapd path populates at highway speed on WA/OR tiles?; proxy free-tier rate
limit vs ~1/min; real POLICE lateral precision vs OSM carriageway separation; lower-left region free (it is).

## Charger prices and the price-drop banner (juiceprice2pnw, 2026-11-29)
Display and data only. Code: `system/location_services/charger_prices.py`; toggle **Disable Charger Prices**
(`DisableChargerPrices`, default `0`, both cars). Disable Location Services also turns it off, including the download.

- **Data:** the owner's `prices-tesla.json` (Supercharger time-of-day bands, Pacific clock hours, `to` exclusive,
  may wrap midnight; member prices, used for both cars) and `extra-stations.json` (flat prices) from
  `https://dirkpetersen.github.io/juice-heist/data/`. Fetched at start, then daily; retry every 30 min after a failure.
  Strict validation (whole file rejected on any bad field, 256 KB cap, https only). Last good copy in
  `/data/pnw/location/juice/`; bundled snapshot in `data/chargers/` as fallback. A download made before the clock
  synced gets its age stamped once the clock is valid.
- **EV line:** `$0.41 ($0.21 in 25m)`; `~` before the distance = position approximate; `(prices Nd old)` past 48 h,
  `(built-in prices)`, `(price age unknown)`, or `$? (no clock)` before the wall clock is valid.
- **Charger positions:** reviewed site-id -> AFDC-id table `SITE_AFDC` (the owner's Tesla coordinates are mostly
  town geocodes). Unmatched: `vancouver_winco_hwy99` (approximate) and `cowlitz_crossing_evcs` (address).
- **Banner** (green, **steady** since juicebox2pnw 2026-12-01, silent, 15 s): only on the bundled Seattle-Corvallis
  route `data/chargers/i5_route.json`, direction from GPS heading vs the route; off the route, no banner. Ahead
  only, within 60 min at the current speed, drops of >= $0.05 only, 25/20 mph speed hysteresis, 5 qualifying ticks.
  The police banner, the red speed-limit warning and openpilot alerts win. Two triggers, each once per charger per
  price drop:
  - **Early box:** the arrival price is >= $0.05 below the price now, or the price drops >= $0.05 more within
    20 min after arrival.
  - **Just-dropped box:** the clock price of a charger ahead dropped >= $0.05 less than 60 s ago. Never for a change
    from before the first tick with a valid clock and prices (boot, clock sync). When several drop in the same
    minute: one box, biggest drop, then nearest. No just-dropped box when the early box for the same drop fired
    less than 2 min ago.
  - **Content:** header; the charger in large bold (`Salem Target  250 kW  14 mi`, then
    `$0.41 -> $0.21 on arrival (ETA 14 min)`, `... after 13 min wait ...` or `... now ...`); then up to 3 rows,
    the cheapest OTHER priced chargers strictly between the car and it, sorted by price, each name, kW, distance,
    price. Rows use the same price moment as the box: each one's own arrival time (early box) or now
    (just-dropped box). Unknown kW shows `? kW`. Fewer than 3: only those; none: no sub-header. Content is frozen
    when the box fires. Long names shrink, then end in `...`; tested with the real Inter fonts for every bundled
    site at 2100 px and 1800 px (sidebar open).
  - **Timing:** a box that is up is never replaced; the next event keeps qualifying and fires when it ends. An
    early box already shown never hides the next-best charger. The daemon publishes a box for 30 s; the UI shows
    it for 15 s of time on screen: frames hidden by the police banner, the red speed-limit warning or an openpilot
    alert pause the count. A box never drawn in its 30 s is dropped and the UI logs it (also under an alert).
- **Charger DB:** `ev_dc_fast.geojson` refreshed from AFDC 2026-11-29 (1776 -> 1835; same filters as
  `other/places/ev-stations/merge_ev_stations.py`). The L2 file on `l2-charger-data` is still the 2026-06 one.
