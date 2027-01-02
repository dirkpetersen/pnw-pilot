"""
VTSC (Vision Turn Speed Control) — tunable constants.  See /home/dp/gh/comma/VTSC.md.

All speeds m/s, accels m/s^2, curvature 1/m. Calibrated to the drive-#3 I-5 Terwilliger log
(apex radius ~415 m, the car held 70 mph = 2.6 m/s^2 lateral and did NOT slow -> driver intervened).
Pure literals (no imports) so the core is unit-testable without the openpilot stack.
"""
# --- the two knobs that shape the behavior -----------------------------------
# Tuned for a SMOOTH, SLIGHT adjustment (driver feedback after the first VTSC drive: 57 was too
# aggressive — only a slight trim is wanted). Higher A_LAT_TARGET = less slowdown; lower A_DECEL = gentler.
A_LAT_TARGET = 2.5    # m/s^2 max lateral accel held through a curve. AGGRESSIVENESS knob: lower = slower
                      #   (more margin). SET 2.5 (Snoqualmie I-90 2026-07-01, see
                      #   drives/2026-07-01/hotspot-drive/DRIVE_REPORT.md): 3.0 under-slowed the tightest curves
                      #   (take-controls); lowered to 2.5 for RELIABLE tight-curve slowing. Safe to be lower now
                      #   because the SPEED-LIMIT FLOOR (vtsc_controller) bounds the downside -> worst case is the
                      #   posted limit, never the old deep over-slow. History: 1.9->2.2 (06-27), 2.2->3.0 then
                      #   ->2.5 (07-01). At Terwilliger (R~415): 3.0->~78 mph, 2.5->~71, 2.2->~67, 1.5->~57.
                      #   Gentler curves scale up automatically: v_safe = sqrt(a_lat/kappa), so R~600 m
                      #   -> ~76 mph (no cap at 70) — only curves tighter than ~R550 bind at all.
A_DECEL      = 1.2    # m/s^2 decel the envelope plans for -> how gently speed bleeds off. ~0.12 g, like
                      #   easing off the gas; for the ~8 mph trim it starts braking ~80 m before the apex.

# --- safety bounds -----------------------------------------------------------
# Drive #4 feedback reshaped the goal: the absolute priority is to FINISH slowing BEFORE the apex so we
# can ACCELERATE at the apex. Pre-apex braking may be firmer/earlier if needed (driver doesn't mind), so
# the decel ceiling is raised. The apex behavior is handled by the BRAKE->HOLD->RELEASE state machine.
A_DECEL_MAX     = 2.5   # m/s^2 HARD ceiling on commanded decel (rate-limit) — raised from 1.5 so VTSC CAN
                        #   brake firmly enough (~0.25 g) to reach curve speed BEFORE the apex. Still bounded
                        #   so it can never slam.
A_RELAX         = 1.5   # m/s^2 rate the applied cap eases back UP (apex reached / curve cleared) -> smooth
                        #   acceleration out to cruise, never a jump

# --- apex state machine (drive #4; speed-gated drive #5) ---------------------
# Zones by TIME-TO-APEX (apexDist / vEgo), so they scale with speed — BUT the HOLD/RELEASE
# transitions are now ALSO gated on having actually slowed to ~curve-safe speed (drive #5 Terwilliger
# log: the old time-only logic froze the cap into HOLD ~1.2 s before the apex while still ~20 mph hot,
# then RELEASED/accelerated right at the apex while ~27 mph over safe — driver disengaged):
#   tta >  HOLD_TTA_S, OR still above safe speed (and apex still ahead) -> BRAKE  (reduce toward safe)
#   close to apex AND at safe speed -> HOLD     (maintain, never reduce further)
#   at the apex AND at safe speed (or curve straightens) -> RELEASE  (accelerate back to cruise)
# Never reduce AT/after the apex (tta <= APEX_TTA_S -> HOLD at worst, never a fresh brake); we only
# avoid ACCELERATING out while still materially too fast.
# sharpcurve2pnw: shifted EARLIER so the curve ENTRANCE is the slowest point and we accelerate out
# BEFORE the apex (driver: "the entrance should be the slowest... at the apex you should be able to
# accelerate, sometimes even before the apex"). Reach curve-safe speed ~APEX_FINISH_S before the apex
# (~the entrance), HOLD briefly, then RELEASE ~APEX_TTA_S before the apex. The at-safe gate
# (RELEASE_SPEED_MARGIN) still guards RELEASE, so we only accelerate pre-apex once actually slowed to
# curve-safe speed -> there's lateral margin at the apex.
HOLD_TTA_S      = 2.5   # s; reach this far from the apex (~the entrance) at safe speed, then HOLD (stop reducing)
HOLD_EXIT_MARGIN_S = 0.5  # vtscpass2pnw: a HOLD goes back to BRAKE only when tta > HOLD_TTA_S + this ...
HOLD_EXIT_CYCLES   = 3    # ... for this many consecutive cycles (no hold<->brake flapping on a hovering apex)
APEX_TTA_S      = 1.2   # s; begin accelerating out BEFORE the apex (only once at safe speed)
RELEASE_SPEED_MARGIN = 0.10  # release/hold only when vEgo <= vCurveSafe*(1+this); else keep braking/holding
APEX_FINISH_S   = 2.5   # s; reach curve-safe speed this long BEFORE the apex (~the entrance = slowest point)
CONFIDENCE_CUT  = 0.5   # m/s (~1.1 mph) immediate cap cut the instant a binding curve is detected, so the
                        #   driver immediately feels VTSC engage (per drive #4). Then braking continues.
# vtscfloor2pnw release-later (owner 2026-09-29, option 2): once the state machine is in RELEASE, keep the cap FROZEN instead of climbing
# while the binding target (< 1.3 x vEgo) is still falling (> REL_DEFER_FALL_EPS within REL_DEFER_WINDOW_S) or the binding source just
# switched (map -> camera collapses the apex distance); then while vEgo > 1.10 x the fresh camera speed. The state machine is untouched
# (re-arm to BRAKE for a new curve runs as today), so the cap is never higher than today's. Bounded: REL_DEFER_MAX_S per curve.
REL_DEFER_WINDOW_S = 0.5
REL_DEFER_FALL_EPS = 0.5    # m/s
REL_DEFER_MAX_S    = 5.0    # = 2 x HOLD_TTA_S
# noaccelcurve2pnw (owner 2026-10-26): a curve row (curve DB or mapd polyline) this close ahead that is uncomfortable at the SET speed stops
# the Raven from accelerating toward the set speed past the curve's own comfortable speed sqrt(A_LAT_TARGET / k) (never below the car's
# speed). Owner value: 200 m.
NO_ACCEL_CURVE_AHEAD_M = 200.0
CLEAR_CYCLES    = 5     # cycles with no curve before RELEASE -> IDLE (debounce the exit so we don't re-brake
                        #   on the curve we just left)

V_MIN           = 6.7   # m/s (~15 mph) floor — never command a curve speed below this
MIN_CURVATURE   = 1e-4  # 1/m; at or below this the path is "straight" (ignored)
# ces-i90-2pnw: GUARANTEED >=1 mph cue on EVERY real bend. A gentle curve whose curve-safe speed stays
# ABOVE cruise (the decel envelope never binds) used to get NOTHING; the driver wanted a definite "I see
# the curve" dip at the START of every curve. CUE_MIN_CURVATURE is that trip threshold: ~5 deg of heading
# change over the upcoming ~200 m of road == radius ~2300 m. It sits ABOVE straight-road / lane noise
# (MIN_CURVATURE, R~10 km) and BELOW where VTSC already brakes for real (~R840 m @ 90 mph), so it only
# adds the CONFIDENCE_CUT (>=1 mph) nibble in the "mild curve" band and changes nothing else. The same
# state machine then holds the dip through the bend and eases back out -> nothing stacks (floor is
# v_cruise - CONFIDENCE_CUT, never lower for a cue-only curve). Pure geometry: curvature = 1/radius.
CUE_HEADING_RAD = 5.0 * 3.141592653589793 / 180.0  # 5 degrees, in radians
CUE_OVER_M      = 200.0                             # ...measured over the upcoming ~200 m of path
CUE_MIN_CURVATURE = CUE_HEADING_RAD / CUE_OVER_M    # ~4.36e-4 1/m  (radius ~2292 m)
LOOKAHEAD_MAX_S = 8.0   # s; only trust the model's predicted path out to here
# The big model's path (bigcurve3pnw) has the same limit. 9.5 s gave nothing in the recordings but the 0.5 m/s cut up to 1.2 s earlier (CURVEBIG3PNW.md).
# An answer may be so many frames older than modelV2 (0.2 s, 7 m at 80 mph): switch.py lets the big model drive on one that old too. An older one is a loss.
BIG_AGE_FRAMES = 4
CURVE_MIN_POINTS = 3    # debounce: require the curve sustained over >= this many cycles before braking

# --- map curve speed (MTSC) — added on ces-i90-2pnw from the Snoqualmie Pass drive ----------
# VTSC is otherwise VISION-ONLY (model path curvature, ~5-6 s horizon). On a sharp curve the model sees
# it too LATE to finish braking before the entry (drive feedback "4:56": the decel happened IN the
# curve, should have been before it). pfeiferj mapd publishes MapTargetVelocities (per-point curve
# safe-speeds) with a much longer horizon, so folding the map curve in as an additional brake source
# lets VTSC begin braking earlier AND catch sharp curves the vision under-reads (Snoqualmie summit: map
# target ~58 mph while vision capped at ~82). Default ON via the VtscMapCurves param: the new pfeiferj
# mapd is reliable enough to lean on (map safe-speeds were the old MTSC deferral reason). The map curve
# is fed through the SAME decel-limited + floored (V_MIN) + only-reduce state machine as the vision path,
# so even a wrong map speed brakes SMOOTHLY (never slams) and stays bounded — which is what makes
# defaulting it ON safe. Set VtscMapCurves=0 to fall back to vision-only.
MAP_LOOKAHEAD_S   = 12.0  # s; trust map curve targets within v_ego * this (longer reach than vision's 8 s)
MAP_MIN_SLOWDOWN  = 4.5   # m/s; only fold a map curve whose (scaled) target is this far below cruise (~10 mph)
# curvefloor2pnw (2026-08-18): how DEEP the minimum-slowdown floor is allowed to go when the MTSC
# scale has erased a curve mapd flagged. 0.0 = the flat minimum notch (set - MAP_MIN_SLOWDOWN, ~10 mph
# off the SET speed). 1.0 = bound by mapd's own raw advisory, itself clamped to the posted speed limit
# (never deeper than the limit -- which the SPEED-LIMIT FLOOR in the controller already enforces, so
# this grants no new authority). Values between interpolate.
#
# DEFAULT 0.0, deliberately. Measured on the Seattle->Corvallis corridor 2026-08-18: the I-84-style
# sweeper the driver comfortably took at 85 mph is INDISTINGUISHABLE in map data from the Woodland
# curve that forced a takeover (both raw ~24-27 m/s, set 40.2, limit 31.3). No depth setting fixes the
# takeovers without also slowing curves that were already fine -- so the map path gets only the cheap
# safety net, and the real discrimination has to come from VISION (which can measure the curve rather
# than guess at it). Raise this only with drive evidence.
#
#   depth   Woodland(need ~72)   left turn(need <63)   I-84 sweeper(must NOT slow)
#   0.0          80 mph                60 mph                80 mph
#   0.5          75 mph                56 mph                75 mph
#   1.0          70 mph                51 mph                70 mph
MAP_FLOOR_DEPTH   = 0.0

# dbfirst2pnw (owner design 2026-10-01): the flat notch above is blind to HOW sharp an OSM-flagged curve is ("OpenStreetMap does not tell how sharp a
# curve is; our curve database should be better"). On the Raven, with the curve brain acting and curve.json tesla.vtsc_db_first not off:
#   * COVERED point (the curve DB has a row with authority at it in the driving direction: driven and measured, incl. measured-straight): the OSM
#     fold is NOT applied to that map point at all; the DB (CurveBrain) and vision decide. An override (curve_overrides.json) still wins there.
#   * UNCOVERED point (never driven / row refused): the flat notch becomes a CAP of UNCOVERED_CURVE_LIMIT_RATIO x the posted limit, applied only
#     over the curve (the point's own brake envelope), only when the set speed exceeds it, never raising anything. NO relaxation from the
#     polyline or the camera: Opus's review of vtscmild2pnw showed neither measures the protected curve reliably (dense nodes read unmeasurable,
#     the camera under-reads at range), and a gate that flips is itself a hazard.
#   * posted limit unknown, or no fresh coverage from the brain: today's notch.
# Owner 2026-10-01: 15 % above the limit (first brief said 20 %).
# The posted limit in that cap is the one at the CAR (MapSpeedLimit, the same value the freeway floor uses), not the limit at the curve: a limit
# that changes between the car and the curve is not seen until the car reaches it.
# A road DRIVEN where the table refused the row (<2 dates, dates disagree, Tesla-only) or whose branch was never recorded is NOT "never driven"
# (owner 2026-10-01): it keeps today's notch (mapCov "r" / "b"); only a vertex with no anchor at all gets the cap.
# INSTALL ORDER (Opus review): the table may carry `lowerBound` flags (a 5th branch element + manifest "flags"). The tip's loader REFUSES such a file
# ("anchor N: malformed branch") and turns the curve DB OFF on BOTH cars -- so this code MUST be installed before a flagged table, and a code
# rollback MUST restore the unflagged b72a613b first. This code loads an unflagged table unchanged (and then frees nothing: every row unreliable).
UNCOVERED_CURVE_LIMIT_RATIO = 1.15

# gentlecurve3pnw (Lightning, curve.json lightning.vtsc_gentle_curve): the flat notch, minus the truck's curve penalty, took 75 mph down to 60 in
# interstate curves that needed nothing (2027-01-01: two events, 1.3 to 2.05 m/s^2 at 70+ mph). On a freeway with a known posted limit, a
# FLOORED point whose raw mapd target is still near that limit gets GENTLE_CURVE_LIMIT_RATIO x the limit instead, without the penalty.
# A sharper raw target, a lower or unknown limit and any other road keep the notch. The limit is the one at the car, as above.
GENTLE_CURVE_MIN_LIMIT = 26.8      # m/s (60 mph is 26.82)
# not lower: at the border the target takes (1.10 / 0.95)^2 = 1.34 x the lateral acceleration of mapd's own target (0.90: 1.49 x), and the
# 2026-08-18 takeover curve (raw 60, limit 70) keeps the notch also when the limit at the car reads 65 (0.923)
GENTLE_CURVE_RAW_RATIO = 0.95
GENTLE_CURVE_LIMIT_RATIO = 1.10

# --- sharpcurve2pnw: earlier lookahead + regen-coast slowdown for blind curves -
# Root cause of the recurring sharp-curve "TAKE CONTROL" (I-90 descents): pfeiferj mapd publishes a
# FIXED 500 m path horizon (MIN_WAY_DIST in mapd/settings/const.go), but VTSC only scanned
# v_ego*MAP_LOOKAHEAD_S (~370 m @ 70 mph) and CES ~310 m — throwing away ~130-190 m (~6 s) of warning,
# so on the blindest curves the slowdown started too late.
# Driver model (EV / Model S): "on the freeway braking should almost never be required; as soon as you
# decelerate, regen [recoup] makes it much slower." Lifting the accelerator gives ~0.2 g of regen, which
# is plenty to bleed curve speed IF we see the curve early enough. So the fix leans on LOOKAHEAD + REGEN,
# not friction braking. Goal: get off the gas early so the curve ENTRANCE is the slowest point, then
# accelerate out (sometimes before the apex). All changes ride the CES master and only ever REDUCE speed:
#   1) scan the FULL available 500 m and pick the most-binding curve by decel envelope (not nearest);
#   2) cap the normal commanded decel to regen authority (REGEN_A_DECEL) -> coast/regen, no friction brake;
#   3) allow firm friction braking (SHARP_A_DECEL_MAX) ONLY as a last resort when regen alone can't reach
#      curve-safe speed before a blind SHARP curve's entrance (anti-take-control); still bounded — no slam.
MAP_SOURCE_HORIZON_M = 500.0  # m; mapd's hard MIN_WAY_DIST cap — no path data exists beyond this (don't scan past)
MAP_BRAKE_MARGIN_M   = 40.0   # m; cushion added to the computed brake distance when sizing the scan horizon
REGEN_A_DECEL        = 2.0    # m/s^2 (~0.2 g) EV regen authority — NORMAL commanded-decel ceiling (no friction brake)
SHARP_CURVE_V        = 30.0   # m/s (~67 mph); a map curve target below this is "sharp" (in sync with CES CURVE_SHARP_MAP_V)
SHARP_A_DECEL_MAX    = 2.8    # m/s^2 LAST-RESORT friction-brake ceiling, only when regen can't make a sharp curve — bounded

# --- twisty-DESCENT base trim ("auto-lower the set on twisty descents") -------
# Backstop for blind sharp curves on a winding DOWNHILL — where gravity fights regen and packed blind
# curves are the take-control risk. ONLY trims when BOTH (a) several curves are packed into the upcoming
# 500 m AND (b) the road is descending (pitch < TWISTY_DESCENT_PITCH): hold a lower base cruise through
# the section instead of releasing to full set speed between each blind curve. A FLAT twisty section is
# left at full speed (per-curve VTSC handles it) so we don't lose speed where it isn't needed (driver:
# "we do not want to lose any speed overall"). Bounded by TWISTY_MIN_FACTOR; only ever reduces -> safe.
TWISTY_MIN_CURVES    = 3       # >= this many binding curves within the horizon => "twisty section"
TWISTY_SLOWDOWN      = 3.0     # m/s; a map point counts as a curve when its target is this far below cruise
TWISTY_MIN_FACTOR    = 0.82    # never trim the section base below this * v_cruise (~18% floor, descents only)
TWISTY_DESCENT_PITCH = -0.035  # rad (~ -2 deg); road pitch below this is treated as a descent (trim active)
# I-90 22:08-22:10 PT 2026-06-27: mapd's curve targets (60-68 mph at a 90 set) were the BINDING floor,
# ~10 mph too conservative. Carry more speed through map curves by scaling the map target up (then capped
# at cruise). 1.12x ~= +8 mph at 65; still decel-limited + V_MIN-floored downstream, so it can never slam.
# sharpcurve2pnw iter2 (2026-07-08 US-20 downhill-left takeover, 02:13:32Z): a FLAT 1.8 scale is right
# for freeway sweepers (mapd's raw targets absurdly low there) but let a genuinely TIGHT rural curve cap
# at 71 mph -> late -1.5 m/s2 e2e brake -> driver takeover. Scale is now TIERED by the RAW map target:
# tight curves (raw <= MAP_SCALE_BP[0]) get only MAP_SCALE_MIN inflation (trust mapd where it matters),
# sweepers (raw >= MAP_SCALE_BP[1]) keep the full MAP_SPEED_SCALE override. Linear between.
# Tonight's curve: raw ~17.6 m/s -> old cap 71 mph, tiered cap ~58 mph (matches the speed the driver chose).
MAP_SCALE_MIN     = 1.35  # scale at/below MAP_SCALE_BP[0] raw target (tight curves)
MAP_SCALE_BP      = (13.4, 29.0)  # m/s raw map target (30 mph .. 65 mph) — interp band for the scale


def tiered_map_scale(tv_raw: float) -> float:
  """sharpcurve2pnw iter2: the effective MTSC scale for a RAW map target speed (m/s). Tight curves get
  MAP_SCALE_MIN, sweepers get MAP_SPEED_SCALE, linear between. Single source of truth — used by BOTH
  the VTSC/MTSC fold (vtsc_pnw.most_binding_map_curve) and CES's sharp-curve classification
  (ces_pnw.decide_active) so cap and trigger always agree on what a map target 'really means'."""
  lo_bp, hi_bp = MAP_SCALE_BP
  if tv_raw <= lo_bp:
    return MAP_SCALE_MIN
  if tv_raw >= hi_bp:
    return MAP_SPEED_SCALE
  return MAP_SCALE_MIN + (MAP_SPEED_SCALE - MAP_SCALE_MIN) * (tv_raw - lo_bp) / (hi_bp - lo_bp)
MAP_SPEED_SCALE   = 1.8   # >1 = carry more speed through map curves (less conservative MTSC). RAISED
                          #   1.12 -> 1.5 (Snoqualmie I-90 2026-07-01): map safe-speeds came back absurdly low
                          #   (mapV 22-29 mph on curves taken at 60-85), over-capping + forcing throttle
                          #   overrides. RAISED 1.5 -> 1.8 (I-84 2026-07-06): even at 1.5 the map fold was
                          #   the binding cap through the 09:42-09:48 sweeping-curve cluster (708/756
                          #   gas-override-at-speed ticks were in CHILL -> VTSC/MTSC, not CES; raw targets
                          #   24-36 m/s on curves driven at 79-86 mph). VISION VTSC remains the independent
                          #   safety net for real curves; still decel-limited + V_MIN-floored + speed-limit
                          #   floor downstream, so it can't slam and the downside is bounded.

# --- profiles (DEFAULT vs GENTLE) -------------------------------------------
# The above constants are the DEFAULT tune. On a winding highway the default tune can SAWTOOTH: VTSC
# releases all the way to cruise at each apex then re-brakes for the very next curve, so speed bounces
# repeatedly and feels unsettled. The GENTLE profile fixes the sawtooth and softens the ride:
#   - never brake harder than ~0.15 g for a vision curve (A_DECEL_MAX 2.5 -> 1.5)
#   - recover speed SLOWLY after a curve (A_RELAX 1.5 -> 0.6, ~1.3 mph/s) so a follow-on curve in a
#     SERIES catches a still-reduced speed instead of a re-accelerated one -> the car settles at a
#     sustained gentle speed through the winding section rather than bouncing
#   - bleed speed off more gently approaching the curve (A_DECEL 1.2 -> 1.0)
#   - a hair less slowdown so trims feel light (A_LAT_TARGET 1.9 -> 2.0)
# Only ever makes VTSC GENTLER (still decel-limited, still floored, still <= v_cruise) — safe.
DEFAULT_PROFILE = dict(A_LAT_TARGET=A_LAT_TARGET, A_DECEL=A_DECEL, A_DECEL_MAX=A_DECEL_MAX, A_RELAX=A_RELAX)
GENTLE_PROFILE  = dict(A_LAT_TARGET=2.5, A_DECEL=1.0, A_DECEL_MAX=1.5, A_RELAX=0.6)  # A_LAT tracks DEFAULT (->2.5, 2026-07-01)

# light-ces-gentle: which profile is used is USER-SELECTED via CESMode (1=Light->GENTLE,
# 2=Standard->DEFAULT) in vtsc_controller.py, on ANY car — no car/fingerprint gating.
