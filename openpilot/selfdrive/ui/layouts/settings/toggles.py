import time

from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.params import Params, UnknownKeyName
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import multiple_button_item, toggle_item
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.controls.lib.pnw_vehicle import PnwVehicle
from openpilot.system.tailscale import status as ts_status
from openpilot.system.curvedb import status as cdb_status
from openpilot.system.jetlink_pnw import adapter as jetlink

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants

# Description constants
try:
  from openpilot.selfdrive.monitoring.dm_config import HIGHWAY_DEFAULT_POSE_S as _DM_HWY_POSE_S, \
      HIGHWAY_DEFAULT_PHONE_S as _DM_HWY_PHONE_S
except Exception:
  cloudlog.exception("toggles: dm_config defaults not readable, the Driver Monitoring text shows fixed numbers")
  _DM_HWY_POSE_S, _DM_HWY_PHONE_S = 30.0, 60.0

# rain2pnw: the help text quotes the SOURCE default magnitudes so it can never drift from the code
# (same discipline as DmMode). The device-local /data/pnw/rain.json can retune the actual values.
try:
  from openpilot.selfdrive.controls.lib.pnw_vehicle import _RAIN_DEFAULTS as _RAIN
  _RAIN_LIGHT_MPH, _RAIN_HEAVY_MPH = _RAIN["light_mph"], _RAIN["heavy_mph"]
except Exception:
  cloudlog.exception("toggles: rain defaults not readable, the Rain slowdown text shows fixed numbers")
  _RAIN_LIGHT_MPH, _RAIN_HEAVY_MPH = 3.0, 5.0

DESCRIPTIONS = {
  "OpenpilotEnabledToggle": tr_noop(
    "Use the openpilot system for adaptive cruise control and lane keep driver assistance. " +
    "Your attention is required at all times to use this feature."
  ),
  "DisengageOnAccelerator": tr_noop("When enabled, pressing the accelerator pedal will disengage openpilot."),
  "LongitudinalPersonality": tr_noop(
    "Standard is recommended. In aggressive mode, openpilot will follow lead cars closer and be more aggressive with the gas and brake. " +
    "In relaxed mode openpilot will stay further away from lead cars. On supported cars, you can cycle through these personalities with " +
    "your steering wheel distance button."
  ),
  # fordgap2pnw: shown instead where the car's own gap setting is the following distance (PnwVehicle.truck_gap)
  "LongitudinalPersonalityTruckGap": tr_noop(
    "On this truck the gap button on the steering wheel sets the following distance (1 to 4 bars, shown on the truck's display). " +
    "This setting does not change the distance. It only changes how smoothly openpilot uses the gas and brake with 3 or 4 bars: " +
    "Aggressive reacts faster, Standard and Relaxed are smoother. With 1 or 2 bars openpilot always reacts fast."
  ),
  # tesladial2pnw: the same where the distance dial of the stalk does it (PnwVehicle.dial_gap)
  "LongitudinalPersonalityDialGap": tr_noop(
    "On this car the distance dial on the cruise stalk (1 to 7) sets the following distance. This setting does not change the distance. " +
    "It only changes how smoothly openpilot uses the gas and brake from position 2 on: Aggressive reacts faster, Standard and Relaxed " +
    "are smoother. At 1 openpilot always reacts fast. Until the car has given a dial position, this setting sets the distance too."
  ),
  "IsLdwEnabled": tr_noop(
    "Receive alerts to steer back into the lane when your vehicle drifts over a detected lane line " +
    "without a turn signal activated while driving over 31 mph (50 km/h)."
  ),
  "AlwaysOnDM": tr_noop("Enable driver monitoring even when openpilot is not engaged."),
  # dm-variable: numbers below are pulled from the dm_config SOURCE constants so the help text can
  # never drift from the code. Only Default and Highway are described (driver directive 2026-07-11).
  "DmMode": tr_noop(
    "How long you may look away before openpilot alerts. Default = openpilot's standard alert timeouts " +
    "everywhere, with this fork's easier recovery: 2 s of looking at the road clears an orange or red " +
    "alert and restarts the countdown, touching the wheel or pedal clears alerts, a stopped car shows no " +
    "alert until you drive off, and there is a 30 s grace after the camera loses your face. " +
    "Highway = only while a highway is detected, timeouts loosen further " +
    f"(attention {_DM_HWY_POSE_S:.0f} s, phone {_DM_HWY_PHONE_S:.0f} s); on all other roads it stays " +
    "at Default. In both modes, 10 red alerts, or 30 s of red alerts in total, block engagement until the next ignition cycle. " +
    "Monitoring is never disabled and your attention is required at all times."
  ),
  # rain2pnw: driver-selected wet-weather curve margin. Numbers pulled from the source defaults above.
  "RainMode": tr_noop(
    "Slow down extra in curves when it's raining. None = no change. Light = about " +
    f"{_RAIN_LIGHT_MPH:.0f} mph slower through curves. Heavy = about {_RAIN_HEAVY_MPH:.0f} mph slower. " +
    "Applies to both cars. Set it when the roads are wet; return it to None when they dry out."
  ),
  # speedadjust2pnw: auto cruise-speed reduction. Only lowers speed, never raises it; needs openpilot
  # longitudinal control (op-long) to act.
  "AutoSpeedReduce": tr_noop(
    "Automatically reduce your cruise speed. Off = no change. Police = when a police report is about " +
    "30 seconds ahead, ease down to the speed limit + 5 mph, then return to your set speed once past. " +
    "Police + Limits = also lower your speed by the same percentage the posted limit drops (and restore " +
    "it when the limit rises). Only reduces speed, never raises it; requires openpilot longitudinal."
  ),
  'RecordFront': tr_noop("Upload data from the cabin camera and help improve the driver monitoring algorithm."),
  "IsMetric": tr_noop("Display speed in km/h instead of mph."),
  # tailscale2pnw / toggles2pnw: Remote SSH is ENABLED by default; this is the opt-OUT toggle. The live status line
  # is appended in TogglesLayout._tailscale_text().
  "DisableTailscale": tr_noop(
    "Remote SSH over your own Tailscale network: once configured it is ON by default, so you can reach this device " +
    "by SSH from anywhere. To configure it, put your Tailscale auth key on the device once (see docs/pnw/TAILSCALE.md); " +
    "until then the status reads \"unconfigured\" and nothing is downloaded or started. Once a key is in place it " +
    "downloads about 36 MB (never while driving), so set it up on Wi-Fi. Status: connected, disconnected (switched " +
    "off here, or no network link), unconfigured, connecting, installing, or error with the reason. " +
    "Your SSH keys still decide who can log in. Turn this ON to disable Remote SSH: the Tailscale daemon is stopped."
  ),
  # curvedbpull2pnw: the device pulls the approved curve-DB table; ON by default, this is the opt-OUT toggle. Live status appended.
  "DisableCurveDbAutoInstall": tr_noop(
    "Curve DB auto-install is ON by default: when the device is on an unmetered network and parked or off, it checks once an hour " +
    "for a newer approved curve table, downloads it (under 1 MB) and swaps it in. The old table is kept as a backup, the new one " +
    "takes effect at the next drive start, and the device never reboots for it. If the table was changed by hand, auto-install " +
    "holds and never overwrites it. Applies to both cars. Turn this ON to disable auto-install."
  ),
  # sleep2pnw: ON by default on both cars; this is the opt-OUT toggle.
  "DisableSleepDetection": tr_noop(
    "Sleep detection is ON by default: when the driver camera sees a sleeping driver for 3 s you get an alert, at 11 s a red " +
    "alert (with openpilot longitudinal control the car also slows down), and 15 sleep alerts in one drive block engagement " +
    "until the next ignition cycle. Sleep detection on " +
    "this driver camera model is not yet proven. Applies to both cars. Turn this ON to disable it: sleep is then only logged, " +
    "with no alert, no slowdown and no lockout. The other driver monitoring alerts do not change."
  ),
  "RecordAudio": tr_noop("Record and store microphone audio while driving. The audio will be included in the dashcam video in comma connect."),
  # mapdstate2pnw: repurposed from the old "Get map for this location" on-demand-download toggle.
  # Coverage is now automatic (mapd_configd downloads the state/nation you're currently in as soon as
  # it detects you're uncovered) — this toggle's only job now is to force a re-download of a map that's
  # gone stale, by deleting it so the automatic downloader picks it back up.
  "RefreshLocationMap": tr_noop(
    "Delete the downloaded offline OSM map for the state (or country) you're currently in, and immediately " +
    "re-request it fresh — maps also download automatically as soon as you enter a state with no map data — " +
    "use this only if you suspect the map for your current location is stale or corrupted. Enabled only " +
    "when there is a downloaded map here to refresh; requires a GPS fix, and is a no-op if a download is " +
    "already in progress."
  ),
  # mapd2pnw / toggles-invert2pnw: OSM speed-limit display is ON by default; this is the opt-OUT toggle.
  "NoSpeedLimitDisplay": tr_noop(
    "OpenStreetMap speed limits show on the onroad screen and flash a warning when the limit drops. " +
    "It is ON by default — the first time you enter a state with no map data, openpilot downloads the " +
    "whole state automatically (on any network; the sign shows \"-\" until the download completes). " +
    "Requires a GPS fix to display a limit. Turn this ON to hide the display and warning."
  ),
  # fordtsr2pnw / toggles2pnw: the Lightning's own traffic-sign speed limit, weighed against the map limit by Auto speed
  # reduce. ON by default in behaviour; this is the opt-OUT toggle.
  "DisableFordSignSpeedLimit": tr_noop(
    "By default the F-150 Lightning's own traffic-sign camera speed limit is used together with the map. When the two " +
    "disagree for a few seconds, the camera wins as long as it does not raise the limit (a work zone's lower sign, or a " +
    "map glitch that drops the limit to the wrong road's). With no map speed limit at all, the camera limit is always " +
    "used, even with this ON. Affects Auto speed reduce only. Turn this ON to ignore the camera limit while a map limit " +
    "exists. In BC / km/h countries turn this ON until the camera's km/h limit has been measured (mainland BC is already " +
    "map-only; where there is no map limit the sign number is still used). " +
    "F-150 Lightning only."
  ),
  # gashold2pnw: the gas pedal declines a speed-limit slowdown (speedadjust). Runs by default; this is the opt-OUT toggle.
  "DisableGasSpeedHold": tr_noop(
    "By default, when Auto speed reduce slows down for a lower speed limit and you press the gas, the car holds the speed " +
    "at which you release it, up to your set speed, until the speed limit changes. It also ends when you change the set " +
    "speed or when cruise goes off. Slowdowns for police, curves and the next lower limit still apply. Turn this ON to " +
    "disable it: the car then slows down again after you release the gas."
  ),
  # ssaactive2pnw: Set Speed Assist (longitudinal_planner). Runs by default; this is the opt-OUT toggle.
  "DisableSetSpeedAssist": tr_noop(
    "By default, in Experimental mode the car speeds up to your set speed as long as the driving model does not want to slow " +
    "down. It does not see stop signs or red lights: be ready to brake. It stays below the slowdowns for speed limits, police, " +
    "curves and cars ahead. Turn this ON to disable it: the driving model then chooses the speed."
  ),
  # wheelnoise2pnw: smoothed P term in longcontrol. Runs by default; this is the opt-OUT toggle.
  "DisableSmoothSpeedControl": tr_noop(
    "By default openpilot smooths the measured acceleration of the truck, so that noise from the wheels does not move the gas and " +
    "brake. When it wants to brake harder than lightly, nothing is smoothed. Turn this ON to disable it and compare. It changes " +
    "within about 2 seconds, also while driving. F-150 Lightning with Alpha Long only."
  ),
  # brakelamp2pnw: runs by default, read by the Ford carcontroller; this is the opt-OUT toggle.
  "DisableFordSmootherBrakeLights": tr_noop(
    "By default openpilot slows gently with the motor alone and uses the brakes only when it really brakes or when the motor is too " +
    "weak. The brake lights then flash less: they stay off in light slowing, so the cars behind do not see it, and the brakes are not " +
    "already on before a stronger braking: be ready to brake. Turn this ON to disable it on snow or ice, and with a trailer or a heavy " +
    "load: it is not tested there. Above 95 % charge or with a battery colder than 46 F (8 C) it goes off by itself. It changes within " +
    "about a second, also while driving; during a slowdown it can wait until the brakes are not affected. F-150 Lightning with Alpha Long only."
  ),
  # autostart2pnw: runs by default, read by plannerd; this is the opt-OUT toggle.
  "DisableAutoStart": tr_noop(
    "By default the car starts by itself from a stop when the light turns green or the car ahead drives off, in Experimental mode. " +
    "It can be wrong: watch the road and be ready to brake. The brake or the gas pedal ends the start at once. Turn this ON to " +
    "disable it. It changes within about a second, also while driving. Only with openpilot longitudinal control."
  ),
  # fullstop3pnw: runs by default, read by plannerd; this is the opt-OUT toggle.
  "DisableFullStop": tr_noop(
    "By default the car does not roll through a stop at walking pace: with no car ahead it stops completely, waits about a second, and then " +
    "drives off slowly by itself if the driving model still wants to go, in Experimental mode. It does not look for cross traffic: watch the " +
    "road and be ready to brake. It cannot stop where the car does not slow to walking pace. The gas pedal ends it at once. Turn this ON to " +
    "disable it. It changes within about a second, also while driving. Only with openpilot longitudinal control."
  ),
  # stopnear2pnw: runs by default, read by plannerd; this is the opt-OUT toggle (name: owner 2026-12-27).
  "KeepSafeStopDistance": tr_noop(
    "By default, with the truck's gap setting 1, the truck aims to stop about 5 ft behind a car that stands, often a few feet more, only in " +
    "Experimental mode. Settings 2, 3 and 4 aim at 7, 9 and 11 ft. When a car stands up to about 33 ft beyond a stop line, a " +
    "crosswalk or a person, the truck can roll slowly over the line or toward the person: watch the road and keep your foot ready at the brake. " +
    "Turn this ON if you do not want that: the truck then keeps the longer distance as before. It changes within about a second, also " +
    "while driving. F-150 Lightning with Alpha Long only."
  ),
  # followgap2pnw: runs by default, read by plannerd; this is the opt-OUT toggle.
  "DisableSteadyFollowing": tr_noop(
    "By default, in Experimental mode above 40 mph, the truck follows a moving car at the distance of the truck's gap setting. It speeds up and " +
    "slows down gently, mostly with the motor alone, and gives a car that cuts in room slowly. When a car ahead needs real braking, or the driving model " +
    "brakes, the truck brakes as before. The truck follows nearer than before: watch the road and keep your foot ready at the brake. Turn this ON " +
    "to go back to the old way of following. It changes within about a second, also while driving. F-150 Lightning with Alpha Long only."
  ),
  # jltoggle2pnw: opt-OUT, all of Jetlink. The live status line is appended in TogglesLayout._jetlink_text().
  "DisableJetlink": tr_noop(
    "By default a big driving model on a computer at the comma's USB-C port steers and brakes when it is ready, within narrow limits around the " +
    "model on the comma. When its answers do not come or are too far off, the model on the comma drives again at once, and a sign and a tone say " +
    "BIG MODEL LOST. Without a computer the model on the comma drives. The JL mark at the bottom right is bright green while the big model drives, " +
    "and dark green when it is ready but the model on the comma drives for the moment: keep your hands on the wheel and your eyes on the road. " +
    "In the truck the computer is connected with a USB cable: plug it in only when the status below says so, never before the car is started, or " +
    "the comma can lose power. While this is OFF, the truck's USB-C port does not charge the comma and may not work for other devices until the " +
    "comma is restarted. In the Tesla the computer is connected with a network cable: the comma's USB-C port gets a USB 3 hub with a network port, " +
    "and the car's panda goes into the same hub. Plug the hub in before you start the car; without it there is no mark. Turn this ON to disable " +
    "Jetlink and to remove the mark. F-150 Lightning and Tesla Model S HW3 only, and it can be switched only in Park."
  ),
  "ConditionalExperimentalSwitching": tr_noop(
    "Conditional Experimental Switching (CES): stay in Chill Mode for steady cruising and automatically " +
    "switch to Experimental Mode only for tight curves, low-speed/city driving, stop lights, and when closing " +
    "on a slower lead — then return to Chill. With this on, the top-right button cycles CES / Chill / Experimental " +
    "(orange = forced Experimental). It also slows smoothly for upcoming curves (Vision Turn Speed Control). " +
    "Affects speed/braking only, not steering, and only when openpilot controls longitudinal. NOT a cone/obstacle " +
    "detector and not a substitute for attention — stay ready to brake, especially in construction zones and on curves."
  ),
  "StartInAutomaticMode": tr_noop(
    "With CES Mode on, each drive starts in Experimental (orange wheel symbol). Turn this ON to start in automatic, where CES " +
    "chooses Chill or Experimental. A tap on the wheel symbol changes the mode for that drive. Without a tap a change here " +
    "applies at once. It does nothing with CES Mode Off."
  ),
  "HideCESDebug": tr_noop(
    "Hide the CES debug information box (bottom-right while driving: mode/reason, curve %, VTSC state, " +
    "map status). The box shows by default whenever CES is enabled."
  ),
  "Ces2Core": tr_noop(
    "CES2 decision core (redesign): graded stop-urgency from the model's trajectory endpoint, " +
    "stop-evidence-beats-acceleration precedence at any speed, standstill hold at lights, and " +
    "per-condition debounce. OFF (default) = today's CES decides while CES2 runs shadow-only " +
    "(logged for A/B comparison). ON = CES2 decides. Leave OFF until shadow drives validate it."
  ),
  "CESTurns": tr_noop(
    "CES2 turn-signal condition: below 55 mph, signaling a turn (blinker on with no lane-change " +
    "in progress) switches to Experimental Mode for the maneuver. Only used by the CES2 core " +
    "(shadow or live). Off by default."
  ),
  # auto2pnw / toggles-invert2pnw: nudgeless lane change is ON by default (Tesla + F-150 Lightning);
  # this is the opt-OUT toggle.
  # nudgelesshighway2pnw: the no-touch auto path is now highway-only (driver report: a city-street
  # turn-signal flip triggered an unwanted auto lane change into cross-traffic) — the description
  # below documents that; the steering-wheel nudge itself is unaffected and still works everywhere.
  "NudgeForLaneChange": tr_noop(
    "By default, on a highway/freeway (or above about 45 mph), a lane change starts from the turn " +
    "signal alone, without nudging the steering wheel — hold the blinker for about 0.75 seconds and " +
    "openpilot will change lanes (blocked while the blind spot monitor detects a vehicle). On city " +
    "streets below 45 mph, the turn signal alone does NOT start a lane change — nudge the steering " +
    "wheel to change lanes there, same as making an ordinary turn. Turn this ON to require a " +
    "steering-wheel nudge everywhere, highway included. Keep your hands on the wheel and check your " +
    "surroundings. Tesla and the Ford F-150 Lightning only — other cars always require the nudge."
  ),
  # mads2pnw: INVERTED-POLARITY toggle (same idiom as DisableLaneCentering / NoFordAngleSteering).
  # OFF (the shipping default) = steering survives the brake. ON = stock. It is the working
  # replacement for the never-supported NoDisengageOnBrake toggle, removed in nobrakekey2pnw.
  "DisengageOnBrake": tr_noop(
    "When you press the brake pedal, also stop STEERING. This is ON in stock openpilot. " +
    "Turn it OFF and openpilot keeps steering through a brake press -- braking still hands the " +
    "speed straight back to you, it just no longer takes the steering away too. On the F-150 " +
    "Lightning the truck's own adaptive cruise does the speed and openpilot only steers, so a " +
    "brake tap otherwise takes away everything.\n\n" +
    "With this OFF, openpilot ALSO PRESSES RESUME FOR YOU once you lift fully off the brake, so " +
    "cruise comes back without you touching a button. It resumes ONLY to the speed you had " +
    "already set -- never higher, never a new speed -- and only if the road ahead is clear: no " +
    "close vehicle, none closing fast, within a few seconds of releasing the brake, once per " +
    "brake press. Any further pedal input cancels it, and your foot on the brake always wins.\n\n" +
    "Ford F-150 Lightning and Tesla Model S (HW3) only, and only with a panda flashed with the " +
    "matching lateral-safety firmware -- without it this is locked ON.\n\n" +
    "Tesla Model S: there is no auto-resume. After a brake press, steering stays on and cruise is " +
    "off; pull the cruise stalk to bring cruise back. Pushing the stalk to cancel AFTER the brake " +
    "does not stop steering -- a firm push on the wheel does."
  ),
  # lanecenter2pnw: Lane Centering is ON by default; this is the opt-OUT toggle. Tuning lives in a
  # hot-reloaded file, not the UI, so the description points there rather than to sliders.
  "DisableLaneCentering": tr_noop(
    "Lane Centering nudges steering toward the middle of the lane when both lane lines are clearly " +
    "visible. It is ON by default, applies a small bounded correction, and fades off if lane lines " +
    "become uncertain, you signal a turn, or a lane change starts. Turn this ON to disable it — a " +
    "quick escape hatch if steering ever feels off. Advanced tuning: /data/pnw/lanecenter_tuning.json, on the Lightning lanecenter_tuning.lightning.json."
  ),
  # handsready2pnw: ON by default on the Lightning; this is the opt-OUT toggle.
  "DisableSharpTurnHandsAlert": tr_noop(
    "By default, while openpilot steers a sharp turn below about 33 mph and the lane lines are hard to see, a " +
    "\"Keep hands ready: sharp turn\" alert shows with a soft chime: the truck's steering can be slow to unwind at the " +
    "turn exit. Display only, it never changes steering. F-150 Lightning angle steering only. Turn this ON to hide it."
  ),
  # lead2pnw: ON by default with openpilot longitudinal; this is the opt-OUT toggle.
  "DisableModelLeadPrediction": tr_noop(
    "By default, with openpilot longitudinal control, the follow distance planner also uses the driving model's " +
    "prediction of how the car ahead will speed up or slow down. It is used only to brake earlier, never later, than " +
    "the radar alone. Turn this ON to use the radar alone."
  ),
  # coopsteer2pnw: Tesla Raven cooperative steering, ON by default; this is the opt-OUT toggle (owner
  # 2026-09-27: a toggle's default is always off). A plain toggle_item, so the description does not disable
  # it (that trap is action BUTTONS, not toggles).
  "DisableCoopSteer": tr_noop(
    "EXPERIMENTAL. Cooperative steering is ON by default on the Tesla Model S (HW3): when you push on " +
    "the wheel, openpilot's steering yields toward you in proportion to how hard you push, instead of " +
    "holding its line against your hands, up to about 3 Nm (just below where the car's own steering " +
    "gives up). The yield is limited (at most 12 degrees of steering wheel, less at speed), fades " +
    "away over several seconds if you keep pushing, and goes back to openpilot's line when you let go. " +
    "Turn this ON to disable it. Tesla Model S HW3 only -- no effect on the F-150 Lightning."
  ),
  # fsdguard2pnw: OFF (default) = the guard is on.
  "TeslaCommaOverridesFsd": tr_noop(
    "By default the comma engages only with stock Autosteer and FSD switched off (TACC only), and shows " +
    "\"FSD/Autosteer selected\" otherwise: the comma and FSD cannot both drive. When on, the comma engages even with " +
    "FSD or Autosteer selected (FSD cannot drive while the comma is connected). Tesla Model S HW3 only."
  ),
  # angleenable / toggles-invert2pnw: EXPERIMENTAL angle-primary lateral is ON by default on the
  # F-150 Lightning; this is the opt-OUT toggle.
  # Intentional two-param bridge: NoFordAngleSteering (here) is the only param the driver sees/writes.
  # Steering/control code (opendbc_repo/opendbc/car/pnw_vehicle.py, a separate repo consumed as a
  # submodule) still reads the older positive-sense FordAngleLateral directly and can't be edited from
  # this branch. system/manager/manager.py re-derives FordAngleLateral = not NoFordAngleSteering on
  # every boot, which is what fixes a stray/stale mirror value showing as a "STEER: STOCK" red mismatch.
  "NoFordAngleSteering": tr_noop(
    "EXPERIMENTAL. On the Ford F-150 Lightning, openpilot steers using an angle-primary strategy by " +
    "default instead of the older curvature-based control. First drive at low speed on a quiet road " +
    "and be ready to take over at any time. Falls back to curvature-based control automatically on " +
    "any internal error, regardless of this toggle. Turn this ON to always use curvature-based " +
    "control instead. Ford F-150 Lightning only — this toggle has no effect on the Tesla."
  ),
  # location2pnw / toggles-invert2pnw: the overlay is ON by default; this is the opt-OUT toggle.
  "DisableLocationServices": tr_noop(
    "By default, the lower-left \"Happening Ahead\" overlay shows while on a freeway: the nearest " +
    "police report (Waze), rest area, and EV fast charger ahead. Display-only — never affects " +
    "steering or speed. Turn this ON to hide it."
  ),
  "EvIncludeLevel2": tr_noop(
    "Also show slow Level 2 (AC) chargers in the EV line, not just DC-fast. Off by default."
  ),
  # juiceprice2pnw: prices are ON by default; this is the opt-OUT toggle. Both cars.
  "DisableChargerPrices": tr_noop(
    "By default, the EV line shows the charger's price per kWh now (owner's price list, refreshed daily), " +
    "and a green blinking banner shows when a charger ahead on I-5 will be cheaper when you get there " +
    "or after a short wait. Display-only. Disable Location Services also turns this off. " +
    "Turn this ON to hide prices and the banner."
  ),
  # everdrive2pnw / toggles-invert2pnw: the EverDrive box is ON by default; this is the opt-OUT toggle.
  "DisableEverDrive": tr_noop(
    "By default, when an EverDrive auxiliary charger is connected, a small box in the lower-right " +
    "corner (just below the CES box) shows how much power it is putting in alongside the truck's " +
    "range — for example \"ED:1.4kw,112mi->117mi\" while moving, or \"ED:1.4kw,112mi,+2.7mi/h\" " +
    "when stopped. The box does not appear at all unless an EverDrive is actually " +
    "sending data, so it never shows on the Tesla or on a truck without one. Display-only — never " +
    "affects steering or speed. Turn this ON to hide it."
  ),
  # mapdcargpsdefault2pnw: the car's own GPS feeding the maps is ON by default (Lightning, Tesla HW3); this is the opt-OUT.
  "DisableMapdCarGps": tr_noop(
    "Maps use the comma's own GPS instead of the car's. By default the GPS of the car is used, which keeps maps working when " +
    "the comma's GPS has no signal. F-150 Lightning and Tesla Model S HW3 only. Takes effect at the next start of the comma."
  ),
  # lkafwd2pnw: opt-IN, default OFF.
  "AllowFordLkaFallback": tr_noop(
    "By default openpilot always sends its own lane keeping frame, so Ford's own Lane Keeping Aid and lane-departure " +
    "vibration do not work while the truck runs openpilot. Turn this ON to let Ford's lane keeping work whenever " +
    "openpilot is not steering; openpilot takes over again as soon as it steers. CAN FD Fords (F-150 Lightning) only. " +
    "It is set in the panda when openpilot starts with the car, so it takes effect after a reboot of the comma or a " +
    "full ignition-off. Parked and charging, the truck stays on, so shifting into Drive does not apply it. " +
    "The row shows whether the running drive has it."
  ),
  # lanechgui2pnw: opt-OUT, display only.
  "DisableFordLaneChangeDisplay": tr_noop(
    "By default the truck's own cluster shows openpilot's lane changes: ready, waiting for the lane change, and changing lanes, " +
    "left or right. Turn this ON to disable it, then the cluster gets only what Ford's camera sends. Display only, it never " +
    "affects steering. F-150 Lightning only. " +
    "It is set in the panda when openpilot starts with the car, so it takes effect after a reboot of the comma or a " +
    "full ignition-off. Parked and charging, the truck stays on, so shifting into Drive does not apply it. " +
    "The row shows whether the running drive has it."
  ),
  # toggles2pnw: troubleshooting switch for everything the comma WRITES to the Ford over CAN that is not driving control.
  "DisableFordConvenience": tr_noop(
    "For troubleshooting. Stops the comma from re-arming Pro Power Onboard (the only non-driving CAN write it makes on the " +
    "truck today; chimes and tailgate settings are not comma CAN writes). With this ON, Pro Power goes back to the truck's own " +
    "behaviour (its keep-on setting may reset at ignition). Takes effect within about a second. Steering, cruise and " +
    "buttons are never touched. F-150 Lightning only."
  ),
  # uploadsdefault3pnw: opt-OUT.
  "DisableUploads": tr_noop(
    "By default your drives (road video, driving logs with your position, device logs) are uploaded to the server chosen in Network, " +
    "Advanced, Connect Backend. The default there, PNW, is the private server of the developer of PNW Pilot, who can see these drives. It " +
    "accepts only devices that he has enrolled. Drives go only over a Wi-Fi in your list of preferred networks, small device logs also over " +
    "LTE (at most 50 MB a day). Turn this ON to stop all of it: everything stays on the comma until the disk is full, then the oldest " +
    "drives are deleted."
  ),
  "DeferHDVideoUpload": tr_noop(
    "Hold back the large HD video files (road/wide camera) from uploading while ON; " +
    "logs (qlog/rlog) and low-res video keep uploading. Held files upload normally once " +
    "this is turned OFF (if the disk cleaner has not removed them). Drive files upload only on a Wi-Fi in your list of preferred networks."
  ),
}

# toggles2pnw: car-specific pnw toggles. param -> (capability predicate on PnwVehicle, reason shown when greyed).
# Greyed = disabled and the reason appended to the description; NEVER hidden, and display only (the stored param is
# never written by this table). By capability, not fingerprint. An UNKNOWN car (car_known False: no last-known
# CarParams) leaves every row enabled -- see car_gate(). Rows with extra panda/forcing logic (DisengageOnBrake) keep it
# in _update_toggles but take their car half from here.
CAR_GATED = {
  "DisableCoopSteer": (lambda v: v.coop_steer, tr_noop("Tesla Model S HW3 only")),
  "TeslaCommaOverridesFsd": (lambda v: v.fsd_guard, tr_noop("Tesla Model S HW3 only")),
  "NoFordAngleSteering": (lambda v: v.stock_acc_buttons, tr_noop("Ford F-150 Lightning only")),
  "DisableFordSignSpeedLimit": (lambda v: v.camera_speed_limit, tr_noop("Ford F-150 Lightning only")),
  "DisableGasSpeedHold": (lambda v: v.gas_speed_hold, tr_noop("Tesla with openpilot longitudinal only")),
  "DisableSetSpeedAssist": (lambda v: v.op_long, tr_noop("openpilot longitudinal control only")),
  "DisableSmoothSpeedControl": (lambda v: v.smooth_long_p, tr_noop("F-150 Lightning with Alpha Long only")),
  "DisableFordSmootherBrakeLights": (lambda v: v.motor_first_braking, tr_noop("F-150 Lightning with Alpha Long only")),
  "DisableAutoStart": (lambda v: v.auto_start, tr_noop("openpilot longitudinal control only")),
  "DisableFullStop": (lambda v: v.op_long, tr_noop("openpilot longitudinal control only")),
  "KeepSafeStopDistance": (lambda v: v.truck_gap, tr_noop("F-150 Lightning with Alpha Long only")),
  "DisableSteadyFollowing": (lambda v: v.truck_gap, tr_noop("F-150 Lightning with Alpha Long only")),
  "DisableFordConvenience": (lambda v: v.ford_convenience, tr_noop("Ford F-150 Lightning only")),
  "DisableEverDrive": (lambda v: v.everdrive, tr_noop("Ford F-150 Lightning only")),
  "DisableMapdCarGps": (lambda v: v.car_gps, tr_noop("Ford F-150 Lightning and Tesla Model S HW3 only")),
  "AllowFordLkaFallback": (lambda v: v.ford_lka_fallback, tr_noop("CAN FD Ford (F-150 Lightning) only")),
  "DisableFordLaneChangeDisplay": (lambda v: v.ford_lane_change_display, tr_noop("F-150 Lightning only")),
  "DisableSharpTurnHandsAlert": (lambda v: v.sharp_turn_hands_alert, tr_noop("Ford F-150 Lightning only")),
  "NudgeForLaneChange": (lambda v: v.nudgeless, tr_noop("Tesla and Ford F-150 Lightning only")),
  "DisengageOnBrake": (lambda v: v.mads_lateral, tr_noop("Ford F-150 Lightning and Tesla Model S only")),
  "DisableJetlink": (lambda v: v.jetlink, tr_noop("Ford F-150 Lightning and Tesla Model S HW3 only")),
  "DisableModelLeadPrediction": (lambda v: v.op_long, tr_noop("openpilot longitudinal control only")),
  "StartInAutomaticMode": (lambda v: v.op_long, tr_noop("openpilot longitudinal control only")),
}


def sleep_status_text(disabled: bool, raw) -> str:
  """sleep2pnw: the live line under Disable Sleep Detection, from dmonitoringd (it runs only while the car is on; without its
  status the row shows the setting)."""
  raw = raw.decode() if isinstance(raw, bytes) else (raw or "")
  if raw and raw.startswith("off") == disabled:  # a status from before the toggle was flipped is not shown
    return raw
  return "off, sleep is only logged" if disabled else "on"


SMOOTH_P_LIVE_S = 3.0   # controlsd writes at 5 Hz; the file stays when controlsd is gone


def smooth_p_status_text(disabled: bool, started: bool, controlsd_alive: bool, live, now: float) -> str:
  """wheelnoise2pnw: the live line under Disable Smoother Speed Control. live = controlsd's SteerLimitStatus, now = time.monotonic()."""
  if not started:   # controlsd does not run
    return "off" if disabled else "on at the next drive"
  on = live.get("lpOn") if isinstance(live, dict) else None
  if on is None or not controlsd_alive or not 0. <= now - live.get("lpMono", -1e9) < SMOOTH_P_LIVE_S:
    return "error no live state from controlsd"
  return ("on" if on else "off") + (", changing" if on == disabled else "")


FORD_SAFETY_LKA_FALLBACK = 0x2000  # lkafwd2pnw: opendbc FordSafetyFlags.LKA_FALLBACK
FORD_SAFETY_LANE_CHANGE_UI = 0x4000  # lanechgui2pnw: opendbc FordSafetyFlags.LANE_CHANGE_UI


def strict_param_bool(params, key: str, effect: str = "stock brakes") -> bool:
  """The bytes on disk: get() and get_bool() give False for a damaged file. The Ford carcontroller reads this toggle the same way."""
  try:
    with open(params.get_param_path(key), "rb") as f:
      return {b"0": False, b"1": True}[f.read(2)]
  except (OSError, KeyError) as e:
    raise ValueError(f"toggle file missing or damaged, {effect}: switch the toggle ON and OFF") from e


def auto_start_status_text(disabled: bool, started: bool, live, now: float, tapped: bool = False) -> str:
  """autostart2pnw: the live line under Disable Auto Start. live = plannerd's StopGoStatus, now = time.monotonic(), tapped = the first read after a tap."""
  if not started:
    return "off" if disabled else "on at the next drive"
  auto = live.get("auto") if isinstance(live, dict) else None
  if not isinstance(auto, dict) or not 0. <= now - (auto.get("mono") or -1e9) < SMOOTH_P_LIVE_S:
    return "error no live state from the planner"
  on = auto.get("on")
  if on is None:   # plannerd reads the toggle within 1 s, this line within 2 s
    return "off, changing" if tapped else "error the planner cannot read the toggle, auto start is off"
  return ("on" if on else "off") + (", changing" if on == disabled else "")


def brake_lamp_status_text(disabled: bool, started: bool, live, now: float) -> str:
  """brakelamp2pnw: the live line under Disable Smoother Brake Lights. live = the Ford carcontroller's FordLatStatus, now = time.monotonic()."""
  if not started:
    return "off" if disabled else "on at the next drive"
  on, want = (live.get("blOn"), live.get("blWant")) if isinstance(live, dict) else (None, None)
  if on is None or want is None or not 0. <= now - (live.get("mono") or -1e9) < SMOOTH_P_LIVE_S:
    return "error no live state from the car controller"
  why = live.get("blWhy")   # brakelamplimits2pnw: with blWant False it is what holds the rule off, "" only for an opt-out
  not_read_yet = disabled if want else not disabled and why in (None, "", "toggle unreadable")   # a tap or a repaired file is read within 1 s
  changing = on != want or not_read_yet
  return ("on" if on else "off") + (", changing" if changing else "") + (f" ({why})" if why and not disabled else "")


def lka_fallback_status(toggle_on: bool, started: bool, panda_states, bit: int = FORD_SAFETY_LKA_FALLBACK) -> tuple[str, str]:
  """lkafwd2pnw: (title word, Status line) from what the RUNNING panda has, against the toggle. The bit is set at car init
  (opendbc ford/interface.py) and the truck stays on while parked and charging, so a changed toggle can wait a long time:
  say so, never hide it. Offroad the panda runs no car safety, so there is nothing live to compare. The title word is
  short on purpose: the title shares one line with the switch (test_lka_fallback_title_fits_next_to_the_switch).
  panda_states None or empty = no live, valid pandaStates (an error, never "off").
  lanechgui2pnw uses it too, with its own bit; for an opt-out toggle_on is the FEATURE being wanted, not the switch."""
  if not started:
    return ("later", tr("on, takes effect at the next drive start")) if toggle_on else ("", tr("off"))
  if not panda_states:
    return "error", tr("error no live panda state")
  try:
    ford = [s for s in panda_states if s.safetyModel == "ford"]  # compare the enum, never str() it
    active = any(int(s.safetyParam) & bit for s in ford)
  except (AttributeError, TypeError, ValueError) as e:
    return "error", f"error panda state unreadable ({e})"
  if not ford:  # openpilot disabled (noOutput), card still starting, or another car: the bit means nothing here
    if toggle_on:
      return "idle", tr("not active: the panda does not run Ford safety this drive (openpilot off, starting, or another car)")
    return "", tr("off")
  if active == toggle_on:
    return ("active", tr("active")) if active else ("", tr("off"))
  if toggle_on:
    return "later", tr("takes effect after a reboot or full ignition-off")
  return "still on", tr("still active until a reboot or full ignition-off")


def car_gate(veh, param: str) -> tuple[bool, str | None]:
  """(operable, reason it is greyed or None) for a car-gated toggle. Unknown car -> operable (troubleshooting toggles must be
  settable while parked at home). A param not in the table is operable."""
  if param not in CAR_GATED or not veh.car_known:
    return True, None
  pred, reason = CAR_GATED[param]
  return (True, None) if pred(veh) else (False, reason)


def jetlink_restart_block(sm) -> str | None:
  """jetlink2pnw: why the toggle may not restart openpilot now, or None. Unknown is a no. Offroad there is nothing to restart, and
  carState is dead then (the same test as developer.alpha_long_confirm_should_enable)."""
  if not sm.alive["deviceState"]:
    return "the state of the comma is not known"   # `started` of a message that never came reads False
  if not sm["deviceState"].started and not sm.alive["carState"]:
    return None
  if not all(sm.alive[s] for s in ("carState", "selfdriveState", "madsState")):
    return "the state of the car is not known"
  if sm["selfdriveState"].enabled or sm["madsState"].enabled:
    return "openpilot or MADS is in control"
  if sm["carState"].gearShifter != car.CarState.GearShifter.park:
    return "the car is not in Park"
  return None if sm["carState"].standstill else "the car is moving"


class TogglesLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._ts_read_at = -1e9  # tailscale2pnw: throttle for the status line
    self._ts_text = ts_status.DISABLED_TEXT
    self._cdb_read_at = -1e9  # curvedbpull2pnw: throttle for the status line
    self._cdb_text_v = cdb_status.STARTING_TEXT
    self._uploads_read_at = -1e9  # uploadsdefault3pnw: throttle for the state in the title
    self._uploads_text_v = "uploads on"
    self._sleep_read_at = -1e9  # sleep2pnw: throttle for the status line
    self._sleep_text_v = ""
    self._ford_bit_text: dict[str, tuple[float, tuple[str, str]]] = {}  # lkafwd2pnw / lanechgui2pnw: param -> (read at, status)
    self._smooth_p_read_at = -1e9  # wheelnoise2pnw: throttle for the status line
    self._smooth_p_text_v = ""
    self._brake_lamp_read_at = -1e9  # brakelamp2pnw: throttle for the status line
    self._brake_lamp_text_v = ""
    self._auto_start_read_at = -1e9  # autostart2pnw: throttle for the status line
    self._auto_start_text_v = ""
    self._keep_safe_read_at = -1e9  # stopnear2pnw: the same
    self._keep_safe_text_v = ""
    self._steady_read_at = -1e9  # followgap2pnw: the same
    self._steady_text_v = ""
    self._jetlink_read_at = -1e9  # jetlink2pnw: throttle for the status line
    self._jetlink_text_v = ""
    self._grey_reason: dict[str, str | None] = {}   # toggles2pnw: param -> why it is greyed on this car (None = operable)
    self._is_release = self._params.get_bool("IsReleaseBranch")

    # param, title, desc, icon, needs_restart
    self._toggle_defs = {
      "OpenpilotEnabledToggle": (
        lambda: tr("Enable openpilot"),
        DESCRIPTIONS["OpenpilotEnabledToggle"],
        "chffr_wheel.png",
        True,
      ),
      # light-ces-gentle: CES is the 3-way "CES Mode" selector (Off/Light/Standard) — a multiple_button_item
      # added below like the personality selector, NOT a bool toggle. (Backed by the INT param CESMode.)
      # ces2pnw (driver req 2026-07-10): Hide CES Debug sits RIGHT BELOW the CES Mode selector — the
      # selector is inserted after OpenpilotEnabledToggle inside the build loop, so this next def
      # lands directly under it. Default OFF = debug box visible.
      # expdefault3pnw: opt-OUT, no restart (selfdrived and the button read it live); greyed (CAR_GATED) without openpilot longitudinal.
      "StartInAutomaticMode": (
        lambda: tr("Start in Automatic Mode (CES)"),
        DESCRIPTIONS["StartInAutomaticMode"],
        "experimental_white.png",
        False,
      ),
      "HideCESDebug": (
        lambda: tr("Hide CES Debug Information"),
        DESCRIPTIONS["HideCESDebug"],
        "speed_limit.png",
        False,
      ),
      # ces2core2pnw: CES2 decision core (CES2-STUDY.md). Default OFF = shadow-only A/B logging;
      # sits right under the CES group so the whole CES family reads as one block.
      "Ces2Core": (
        lambda: tr("CES2 Decision Core (Shadow A/B)"),
        DESCRIPTIONS["Ces2Core"],
        "experimental_white.png",
        False,
      ),
      "CESTurns": (
        lambda: tr("CES2 Turn Signal Condition"),
        DESCRIPTIONS["CESTurns"],
        "speed_limit.png",
        False,
      ),
      # auto2pnw / toggles-invert2pnw: nudgeless lane change ON by default (Tesla + F-150 Lightning);
      # opt-OUT toggle. + no-disengage-on-brake (unsupported, greyed)
      "NudgeForLaneChange": (
        lambda: tr("Nudge for Lane Change"),
        DESCRIPTIONS["NudgeForLaneChange"],
        "warning.png",
        False,
      ),
      # mads2pnw: INVERTED — OFF (default) = steering survives the brake, ON = stock. needs_restart
      # is True because the panda only latches the MADS alternative_experience bits at safety-mode
      # init: without the onroad cycle _toggle_callback requests, flipping this would silently do
      # nothing until the next reboot.
      #
      # onetoggle2pnw, AND THE DRIVER NEEDS TO KNOW THIS: this now governs auto-resume too, and it
      # is NOT an instant kill switch. The removed MadsAutoResume toggle was re-read at ~1 Hz, so
      # flipping it OFF stopped a pending resume within a second. This one is baked into
      # CP.alternativeExperience at card start, so flipping it mid-drive triggers an ONROAD CYCLE --
      # openpilot restarts and must be re-engaged. Turning auto-resume off at speed therefore costs
      # an engagement. Aborting a resume in the moment is what the pedals are for: gas or brake
      # cancels it, and the brake is under the driver's foot throughout. (Fable review 2026-09-06.)
      "DisengageOnBrake": (
        lambda: tr("Disengage on brake"),
        DESCRIPTIONS["DisengageOnBrake"],
        "disengage_on_accelerator.png",
        True,
      ),
      # lanecenter2pnw: opt-OUT toggle for a feature that ships ON by default (param default "0" =
      # not disabled). Same idiom as every other bool toggle here (toggle_item, no restart needed —
      # controlsd re-reads DisableLaneCentering at ~1 Hz, see controlsd.py).
      "DisableLaneCentering": (
        lambda: tr("Disable Lane Centering"),
        DESCRIPTIONS["DisableLaneCentering"],
        "warning.png",
        False,
      ),
      # handsready2pnw: opt-OUT, no restart (selfdrived re-reads it at 10 Hz); greyed (CAR_GATED) without the capability.
      "DisableSharpTurnHandsAlert": (
        lambda: tr("Disable Sharp-Turn Hands Alert"),
        DESCRIPTIONS["DisableSharpTurnHandsAlert"],
        "warning.png",
        False,
      ),
      # lead2pnw: opt-OUT, no restart (the planner re-reads it at 1 Hz); greyed (CAR_GATED) without openpilot longitudinal.
      "DisableModelLeadPrediction": (
        lambda: tr("Disable Model Lead Prediction"),
        DESCRIPTIONS["DisableModelLeadPrediction"],
        "chffr_wheel.png",
        False,
      ),
      # coopsteer2pnw: opt-OUT (default off = feature on), no restart (controlsd re-reads it at ~1 Hz).
      # Grayed on a car without PnwVehicle.coop_steer -- display only, see _update_toggles.
      "DisableCoopSteer": (
        lambda: tr("Disable Cooperative Steering (Tesla)"),
        DESCRIPTIONS["DisableCoopSteer"],
        "chffr_wheel.png",
        False,
      ),
      # fsdguard2pnw: no restart (selfdrived re-reads it at 10 Hz); greyed (CAR_GATED) without PnwVehicle.fsd_guard.
      "TeslaCommaOverridesFsd": (
        lambda: tr("Tesla: Comma overrides FSD"),
        DESCRIPTIONS["TeslaCommaOverridesFsd"],
        "chffr_wheel.png",
        False,
      ),
      # angleenable / toggles-invert2pnw: Ford angle-primary lateral ON by default (F-150 Lightning
      # only, capability-gated below); opt-OUT toggle.
      "NoFordAngleSteering": (
        lambda: tr("No Ford Angle Steering"),
        DESCRIPTIONS["NoFordAngleSteering"],
        "warning.png",
        True,
      ),
      "DisengageOnAccelerator": (
        lambda: tr("Disengage on Accelerator Pedal"),
        DESCRIPTIONS["DisengageOnAccelerator"],
        "disengage_on_accelerator.png",
        False,
      ),
      "IsLdwEnabled": (
        lambda: tr("Enable Lane Departure Warnings"),
        DESCRIPTIONS["IsLdwEnabled"],
        "warning.png",
        False,
      ),
      "AlwaysOnDM": (
        lambda: tr("Always-On Driver Monitoring"),
        DESCRIPTIONS["AlwaysOnDM"],
        "monitoring.png",
        False,
      ),
      # sleep2pnw: opt-OUT, no restart (dmonitoringd re-reads it every 2 s); both cars, never greyed.
      "DisableSleepDetection": (
        lambda: tr("Disable Sleep Detection"),
        DESCRIPTIONS["DisableSleepDetection"],
        "monitoring.png",
        False,
      ),
      "RecordFront": (
        lambda: tr("Record and Upload Cabin Camera"),
        DESCRIPTIONS["RecordFront"],
        "monitoring.png",
        True,
      ),
      "RecordAudio": (
        lambda: tr("Record and Upload Microphone Audio"),
        DESCRIPTIONS["RecordAudio"],
        "microphone.png",
        True,
      ),
      "IsMetric": (
        lambda: tr("Use Metric System"),
        DESCRIPTIONS["IsMetric"],
        "metric.png",
        False,
      ),
      # tailscale2pnw / toggles2pnw: opt-OUT (default OFF = Remote SSH enabled). No restart (the tailscale_pnw manager
      # process follows the param). The title carries the live status too, so an error is visible without opening
      # the description.
      "DisableTailscale": (
        lambda: tr("Disable Remote SSH (Tailscale)") + self._tailscale_title_suffix(),
        DESCRIPTIONS["DisableTailscale"],
        "warning.png",
        False,
      ),
      # curvedbpull2pnw: opt-OUT, device-wide (never greyed), no restart; the daemon follows the param.
      "DisableCurveDbAutoInstall": (
        lambda: tr("Disable Curve DB Auto-Install"),
        DESCRIPTIONS["DisableCurveDbAutoInstall"],
        "warning.png",
        False,
      ),
      # mapd2pnw / toggles-invert2pnw: OSM speed-limit display + lower-limit warning ON by default
      # (gates the OSM map download too); opt-OUT toggle.
      "NoSpeedLimitDisplay": (
        lambda: tr("No Speed Limit Display/Warning"),
        DESCRIPTIONS["NoSpeedLimitDisplay"],
        "speed_limit.png",
        False,
      ),
      # fordtsr2pnw / toggles2pnw: camera speed limit, next to the map speed-limit toggle. Opt-OUT (default OFF = camera
      # used); greyed on a car without the capability (display only, see _update_toggles). No restart: speedadjust
      # reads it at ~1 Hz.
      "DisableFordSignSpeedLimit": (
        lambda: tr("Disable Ford Camera Speed Limit"),
        DESCRIPTIONS["DisableFordSignSpeedLimit"],
        "speed_limit.png",
        False,
      ),
      # gashold2pnw: opt-OUT (default OFF = the gas hold runs); greyed without the capability. No restart: read at ~1 Hz.
      "DisableGasSpeedHold": (
        lambda: tr("Disable Gas Speed Hold"),
        DESCRIPTIONS["DisableGasSpeedHold"],
        "speed_limit.png",
        False,
      ),
      # ssaactive2pnw: opt-OUT (default OFF = Set Speed Assist runs); greyed without the capability. No restart: read at ~1 Hz.
      "DisableSetSpeedAssist": (
        lambda: tr("Disable Speed Assist"),
        DESCRIPTIONS["DisableSetSpeedAssist"],
        "speed_limit.png",
        False,
      ),
      # wheelnoise2pnw: opt-OUT (default OFF = P is smoothed); greyed without the capability. No restart: read at ~1 Hz.
      "DisableSmoothSpeedControl": (
        lambda: tr("Disable Smoother Speed Control"),
        DESCRIPTIONS["DisableSmoothSpeedControl"],
        "speed_limit.png",
        False,
      ),
      # brakelamp2pnw: opt-OUT (default OFF = the motor slows first); greyed without the capability. No restart: read at ~1 Hz.
      "DisableFordSmootherBrakeLights": (
        lambda: tr("Disable Smoother Brake Lights"),
        DESCRIPTIONS["DisableFordSmootherBrakeLights"],
        "speed_limit.png",
        False,
      ),
      # autostart2pnw: opt-OUT (default OFF = the car starts by itself); greyed without the capability. No restart: read at ~1 Hz.
      "DisableAutoStart": (
        lambda: tr("Disable Auto Start"),
        DESCRIPTIONS["DisableAutoStart"],
        "speed_limit.png",
        False,
      ),
      # fullstop3pnw: opt-OUT (default OFF = full stop); greyed without the capability. No restart: read at 1 Hz.
      "DisableFullStop": (
        lambda: tr("Disable Full Stop"),
        DESCRIPTIONS["DisableFullStop"],
        "speed_limit.png",
        False,
      ),
      # stopnear2pnw: opt-OUT (default OFF = stops nearer); greyed without the capability. No restart: read at ~1 Hz.
      "KeepSafeStopDistance": (
        lambda: tr("Keep Very Safe Distance Behind Cars"),
        DESCRIPTIONS["KeepSafeStopDistance"],
        "speed_limit.png",
        False,
      ),
      # followgap2pnw: opt-OUT (default OFF = steady following); greyed without the capability. No restart: read at ~1 Hz.
      "DisableSteadyFollowing": (
        lambda: tr("Disable Steady Following"),
        DESCRIPTIONS["DisableSteadyFollowing"],
        "speed_limit.png",
        False,
      ),
      # mapdstate2pnw: "Refresh this location map" — deletes the current region's downloaded tiles so
      # mapd_configd's automatic uncovered-state download re-fetches it. Greyed out when there is no
      # map here to refresh (no fix, or the current spot isn't covered yet); enabled when covered.
      "RefreshLocationMap": (
        lambda: tr("Refresh this location map"),
        DESCRIPTIONS["RefreshLocationMap"],
        "speed_limit.png",
        False,
      ),
      # location2pnw / toggles-invert2pnw: "Happening Ahead" overlay ON by default, with the
      # slow-L2-charger sub-option right below it; opt-OUT toggle.
      "DisableLocationServices": (
        lambda: tr("Disable Location Services"),
        DESCRIPTIONS["DisableLocationServices"],
        "speed_limit.png",
        False,
      ),
      "EvIncludeLevel2": (
        lambda: tr("Display slow Level 2 chargers"),
        DESCRIPTIONS["EvIncludeLevel2"],
        "speed_limit.png",
        False,
      ),
      "DisableChargerPrices": (
        lambda: tr("Disable Charger Prices"),
        DESCRIPTIONS["DisableChargerPrices"],
        "speed_limit.png",
        False,
      ),
      # everdrive2pnw: EverDrive auxiliary-charger power + range box (lower-right, below CES).
      # Display-only, opt-OUT, no restart needed — the UI picks the param up on its next ~5 Hz poll.
      "DisableEverDrive": (
        lambda: tr("Disable EverDrive Display"),
        DESCRIPTIONS["DisableEverDrive"],
        "speed_limit.png",
        False,
      ),
      # mapdcargpsdefault2pnw: opt-OUT; greyed (CAR_GATED, PnwVehicle.car_gps) on a car with no CAN GPS. mapd latches to the
      # relayed GPS for the life of the process, so a change applies at the next reboot (needs_restart stays False: that flag
      # cycles onroad, which does not restart mapd).
      "DisableMapdCarGps": (
        lambda: tr("Disable Car GPS for Maps"),
        DESCRIPTIONS["DisableMapdCarGps"],
        "speed_limit.png",
        False,
      ),
      # lkafwd2pnw: opt-IN; greyed (CAR_GATED, PnwVehicle.ford_lka_fallback) off a CAN FD Ford. Read once at car init (it is
      # a panda safety-param bit), so it applies at the next drive start; needs_restart stays False like DisableMapdCarGps.
      "AllowFordLkaFallback": (
        lambda: tr("Allow Ford lane keeping as fallback") + self._lka_fallback_title_suffix(),
        DESCRIPTIONS["AllowFordLkaFallback"],
        "chffr_wheel.png",
        False,
      ),
      # lanechgui2pnw: opt-OUT; greyed (CAR_GATED, PnwVehicle.ford_lane_change_display) off the Lightning. Read once at car init (a
      # panda safety-param bit), so it applies at the next drive start; needs_restart stays False like AllowFordLkaFallback.
      "DisableFordLaneChangeDisplay": (
        lambda: tr("No Lane Change Display") + self._lane_change_display_title_suffix(),
        DESCRIPTIONS["DisableFordLaneChangeDisplay"],
        "chffr_wheel.png",
        False,
      ),
      # jltoggle2pnw: opt-OUT, needs_restart (modeld reads it at its start); greyed (CAR_GATED).
      "DisableJetlink": (
        lambda: tr("Disable Jetlink"),
        DESCRIPTIONS["DisableJetlink"],
        "network.png",
        True,
      ),
      # toggles2pnw: opt-OUT, no restart (opendbc re-reads it at ~1 Hz). Greyed (CAR_GATED) off the Lightning.
      "DisableFordConvenience": (
        lambda: tr("Disable Ford Convenience Features"),
        DESCRIPTIONS["DisableFordConvenience"],
        "warning.png",
        False,
      ),
      # uploadsdefault3pnw: opt-OUT, no restart (uploader, athenad and curvedb_updated read it before each use)
      "DisableUploads": (
        lambda: tr("Disable Uploads") + " - " + self._uploads_text(),
        DESCRIPTIONS["DisableUploads"],
        "network.png",
        False,
      ),
      # connect2pnw: hold HD video uploads on a precious preferred Wi-Fi; logs keep flowing
      "DeferHDVideoUpload": (
        lambda: tr("Defer HD Video Upload"),
        DESCRIPTIONS["DeferHDVideoUpload"],
        "network.png",
        False,
      ),
    }

    self._personality_text = "LongitudinalPersonality"   # fordgap2pnw, tesladial2pnw: set in _update_toggles
    self._long_personality_setting = multiple_button_item(
      lambda: tr("Driving Personality"),
      lambda: tr(DESCRIPTIONS[self._personality_text]),
      buttons=[lambda: tr("Aggressive"), lambda: tr("Standard"), lambda: tr("Relaxed")],
      button_width=255,
      callback=self._set_longitudinal_personality,
      selected_index=self._params.get("LongitudinalPersonality", return_default=True),
      icon="speed_limit.png"
    )

    # light-ces-gentle: CES Mode selector backed by the INT param CESMode (0=Off, 1=Light gentle profile,
    # 2=Standard tune). Replaces the old CES bool toggle. Greyed when openpilot doesn't control longitudinal.
    self._ces_mode_setting = multiple_button_item(
      lambda: tr("CES Mode"),
      lambda: tr(DESCRIPTIONS["ConditionalExperimentalSwitching"]),
      buttons=[lambda: tr("Off"), lambda: tr("Light"), lambda: tr("Standard")],
      button_width=255,
      callback=self._set_ces_mode,
      selected_index=self._params.get("CESMode", return_default=True),
      icon="speed_limit.png"
    )

    # rain2pnw: "Rain slowdown" selector backed by the INT param RainMode (0=None, 1=Light, 2=Heavy).
    # Applies to BOTH cars (same reduction), so it is NOT car-gated. Defensive selected_index read
    # (any failure -> None) so a params/UI mismatch hides gracefully instead of bricking the UI.
    try:
      _rain_selected = int(self._params.get("RainMode", return_default=True) or 0)
    except Exception:
      cloudlog.exception("toggles: RainMode not readable, shown as None")
      _rain_selected = 0
    self._rain_mode_setting = multiple_button_item(
      lambda: tr("Rain slowdown"),
      lambda: tr(DESCRIPTIONS["RainMode"]),
      buttons=[lambda: tr("None"), lambda: tr("Light"), lambda: tr("Heavy")],
      button_width=255,
      callback=self._set_rain_mode,
      selected_index=_rain_selected,
      icon="speed_limit.png"
    )

    # speedadjust2pnw: "Auto speed reduce" selector backed by the INT param AutoSpeedReduce
    # (0=Off, 1=Police, 2=Police+Limits). Reduce-only cruise cap; greyed when openpilot doesn't control
    # longitudinal. Defensive selected_index read (any failure -> 0) so a params/UI mismatch hides gracefully.
    try:
      _sa_selected = int(self._params.get("AutoSpeedReduce", return_default=True) or 0)
    except Exception:
      cloudlog.exception("toggles: AutoSpeedReduce not readable, shown as Off")
      _sa_selected = 0
    self._speedadjust_mode_setting = multiple_button_item(
      lambda: tr("Auto speed reduce"),
      lambda: tr(DESCRIPTIONS["AutoSpeedReduce"]),
      buttons=[lambda: tr("Off"), lambda: tr("Police"), lambda: tr("Police+Limits")],
      button_width=255,
      callback=self._set_speedadjust_mode,
      selected_index=_sa_selected,
      icon="speed_limit.png"
    )

    # dmroad2pnw: Driver Monitoring timeout selector backed by the INT param DmMode (0=Default: standard
    # timeouts + fork recovery, 1=Highway relaxed on freeway/divided-2-lane only, 2=Relaxed everywhere). Inserted after
    # the Always-On DM toggle below. Not longitudinal-gated — always available. ("Default", not "Off" —
    # monitoring is never off; 0 just means no relaxation.)
    # dm-variable UI gate (driver directive 2026-07-11): the Relaxed option is INVISIBLE unless the
    # device-local /data/pnw/dm.json carries relaxed.enabled=true (set only via the `dm` CLI — never
    # from this UI). Without the unlock the selector offers Default/Highway only, and a stale
    # DmMode=2 is clamped back to 0 so display and behavior agree. Read once at UI start (defensive:
    # any read failure -> locked). Unlocking via `dm relaxed --enable` shows the option after the
    # next UI restart / ignition cycle.
    _dm_relaxed_unlocked = False
    try:
      from openpilot.selfdrive.monitoring.dm_config import read_raw_config, relaxed_enabled
      _dm_relaxed_unlocked = relaxed_enabled(read_raw_config())
    except Exception:
      cloudlog.exception("toggles: dm.json not readable, Relaxed stays locked")
      _dm_relaxed_unlocked = False
    _dm_buttons = [lambda: tr("Default"), lambda: tr("Highway")]
    if _dm_relaxed_unlocked:
      _dm_buttons.append(lambda: tr("Relaxed"))
    _dm_selected = int(self._params.get("DmMode", return_default=True) or 0)
    if not _dm_relaxed_unlocked and _dm_selected >= 2:
      _dm_selected = 0
      try:
        self._params.put("DmMode", 0, block=True)
      except Exception:
        cloudlog.exception("toggles: DmMode not set back to Default, Relaxed is locked")
    self._dm_mode_setting = multiple_button_item(
      lambda: tr("Driver Monitoring"),
      lambda: tr(DESCRIPTIONS["DmMode"]),
      buttons=_dm_buttons,
      button_width=255,
      callback=self._set_dm_mode,
      selected_index=_dm_selected,
      icon="monitoring.png"
    )

    # Resilience (mapd2pnw/3pnwtest): drop any toggle whose param isn't registered in params_keys.h
    # before building the toggles. get_bool() on an unregistered key raises UnknownKeyName; if that
    # escapes here it crashes TogglesLayout init -> the UI crash-loops -> the SDE/DRM display driver
    # panics -> the device warm-reboots. A params/UI version mismatch should hide the toggle, not brick
    # the device. (This exact mismatch happened deploying a branch's params_keys.h that lacked CES keys.)
    _valid_defs = {}
    for _param, _spec in self._toggle_defs.items():
      try:
        self._params.get_bool(_param)
        _valid_defs[_param] = _spec
      except UnknownKeyName:
        cloudlog.error(f"toggles: param {_param!r} not registered in params_keys.h, hiding toggle (params/UI mismatch)")
    self._toggle_defs = _valid_defs

    self._toggles = {}
    self._locked_toggles = set()
    for param, (title, desc, icon, needs_restart) in self._toggle_defs.items():
      toggle = toggle_item(
        title,
        desc,
        self._params.get_bool(param),
        callback=lambda state, p=param: self._toggle_callback(state, p),
        icon=icon,
      )

      try:
        locked = self._params.get_bool(param + "Lock")
      except UnknownKeyName:
        locked = False
      toggle.action_item.set_enabled(not locked)

      # Make description callable for live translation
      additional_desc = ""
      if needs_restart and not locked:
        additional_desc = tr("Changing this setting will restart openpilot if the car is powered on.")
      toggle.set_description(lambda og_desc=toggle.description, add_desc=additional_desc, p=param:
                             tr(og_desc) + (" " + tr(add_desc) if add_desc else "") + self._grey_suffix(p))

      # tailscale2pnw: live status line under the toggle (and, via the title, next to it)
      if param == "DisableTailscale":
        toggle.set_description(lambda: tr(DESCRIPTIONS["DisableTailscale"]) + "\n\nStatus: " + self._tailscale_text())

      if param == "DisableSleepDetection":
        toggle.set_description(lambda: tr(DESCRIPTIONS["DisableSleepDetection"]) + "\n\nStatus: " + self._sleep_text())

      if param == "DisableSmoothSpeedControl":
        toggle.set_description(lambda og_desc=toggle.description: tr(og_desc) + self._smooth_p_suffix()
                               + self._grey_suffix("DisableSmoothSpeedControl"))

      if param == "DisableFordSmootherBrakeLights":
        toggle.set_description(lambda og_desc=toggle.description: tr(og_desc) + self._brake_lamp_suffix()
                               + self._grey_suffix("DisableFordSmootherBrakeLights"))

      if param == "DisableAutoStart":
        toggle.set_description(lambda og_desc=toggle.description: tr(og_desc) + self._auto_start_suffix() + self._grey_suffix("DisableAutoStart"))

      if param == "KeepSafeStopDistance":
        toggle.set_description(lambda og_desc=toggle.description: tr(og_desc) + self._keep_safe_suffix() + self._grey_suffix("KeepSafeStopDistance"))

      if param == "DisableSteadyFollowing":
        toggle.set_description(lambda og_desc=toggle.description: tr(og_desc) + self._steady_suffix() + self._grey_suffix("DisableSteadyFollowing"))

      # lkafwd2pnw: live state, as the panda has it for the running drive (Carbon round 2: applied only at car init)
      if param == "AllowFordLkaFallback":
        toggle.set_description(lambda og_desc=toggle.description: tr(og_desc) + "\n\nStatus: " + self._lka_fallback_text()
                               + self._grey_suffix("AllowFordLkaFallback"))
      if param == "DisableFordLaneChangeDisplay":
        toggle.set_description(lambda og_desc=toggle.description: tr(og_desc) + "\n\nStatus: display " + self._lane_change_display_status()[1]
                               + self._grey_suffix("DisableFordLaneChangeDisplay"))

      if param == "DisableJetlink":
        toggle.set_description(lambda add_desc=additional_desc:
                               tr(DESCRIPTIONS["DisableJetlink"]) + (" " + tr(add_desc) if add_desc else "") + "\n\nStatus: " + self._jetlink_text()
                               + self._grey_suffix("DisableJetlink"))

      if param == "DisableCurveDbAutoInstall":
        toggle.set_description(lambda: tr(DESCRIPTIONS["DisableCurveDbAutoInstall"]) + "\n\nStatus: " + self._curvedb_text())

      # track for engaged state updates
      if locked:
        self._locked_toggles.add(param)

      self._toggles[param] = toggle

      # light-ces-gentle: insert the CES Mode selector right after the main enable toggle
      if param == "OpenpilotEnabledToggle":
        self._toggles["CESMode"] = self._ces_mode_setting
        # rain2pnw: the Rain slowdown selector sits right under CES Mode (same longitudinal group).
        self._toggles["RainMode"] = self._rain_mode_setting
        # speedadjust2pnw: "Auto speed reduce" selector, same longitudinal group.
        self._toggles["AutoSpeedReduce"] = self._speedadjust_mode_setting

      # insert longitudinal personality after NDOG toggle
      if param == "DisengageOnAccelerator":
        self._toggles["LongitudinalPersonality"] = self._long_personality_setting

      # dmroad2pnw: insert the Driver Monitoring timeout selector right after the Always-On DM toggle
      if param == "AlwaysOnDM":
        self._toggles["DmMode"] = self._dm_mode_setting

    self._scroller = Scroller(list(self._toggles.values()), line_separator=True, spacing=0)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _grey_suffix(self, param: str) -> str:
    reason = self._grey_reason.get(param)
    return "\n\n" + tr("Greyed out: ") + tr(reason) + "." if reason else ""

  def _tailscale_text(self) -> str:
    """Status shown for the Tailscale toggle, re-read from params at most every 2 s (render calls this per frame)."""
    now = time.monotonic()
    if now - self._ts_read_at > 2.0:
      self._ts_read_at = now
      try:
        raw = self._params.get("TailscaleStatus")
        raw = raw.decode() if isinstance(raw, bytes) else (raw or "")
        self._ts_text = ts_status.ui_text(not self._params.get_bool("DisableTailscale"), raw)
      except UnknownKeyName as e:
        self._ts_text = f"error status unavailable ({e})"
    return self._ts_text

  def _curvedb_text(self) -> str:
    """Status shown under the Curve DB auto-install toggle, re-read from params at most every 2 s."""
    now = time.monotonic()
    if now - self._cdb_read_at > 2.0:
      self._cdb_read_at = now
      try:
        raw = self._params.get("CurveDbAutoInstallStatus")
        raw = raw.decode() if isinstance(raw, bytes) else (raw or "")
        self._cdb_text_v = cdb_status.ui_text(self._params.get_bool("DisableCurveDbAutoInstall"), raw, time.time())  # noqa: TID251 -- wall clock vs the daemon's epoch
      except UnknownKeyName as e:
        self._cdb_text_v = f"error status unavailable ({e})"
    return self._cdb_text_v

  def _uploads_text(self) -> str:
    """State in the title of Disable Uploads, re-read at most every 2 s."""
    now = time.monotonic()
    if now - self._uploads_read_at > 2.0:
      self._uploads_read_at = now
      try:
        if self._params.get("DisableUploads"):
          waiting = self._params.get("UploadsWaiting")
          self._uploads_text_v = "uploads off" + (f", {waiting} files wait" if waiting else "")
        else:   # the uploader keeps the last refusal until a file goes through
          err = self._params.get("LastUploadError") or ""
          self._uploads_text_v = "uploads on" + (f", server refused ({err})" if err.startswith("HTTP 4") else "")
      except UnknownKeyName as e:
        self._uploads_text_v = f"error status unavailable ({e})"
    return self._uploads_text_v

  def _sleep_text(self) -> str:
    """Status under Disable Sleep Detection: dmonitoringd's SleepDetectionStatus, re-read at most every 2 s."""
    now = time.monotonic()
    if now - self._sleep_read_at > 2.0:
      self._sleep_read_at = now
      try:
        self._sleep_text_v = sleep_status_text(self._params.get_bool("DisableSleepDetection"), self._params.get("SleepDetectionStatus"))
      except UnknownKeyName as e:
        self._sleep_text_v = f"error status unavailable ({e})"
    return self._sleep_text_v

  def _smooth_p_suffix(self) -> str:
    """Status under Disable Smoother Speed Control, re-read at most every 2 s. A greyed row has no status."""
    if self._grey_reason.get("DisableSmoothSpeedControl"):
      return ""
    now = time.monotonic()
    if now - self._smooth_p_read_at > 2.0:
      self._smooth_p_read_at = now
      try:
        if (disabled := self._params.get("DisableSmoothSpeedControl")) is None:
          raise OSError("toggle file missing or empty")
        self._smooth_p_text_v = smooth_p_status_text(disabled, ui_state.started,
                                                     ui_state.sm.alive["controlsState"],
                                                     Params("/dev/shm/params").get("SteerLimitStatus"), time.monotonic())
      except Exception as e:  # the status line must not take the UI down
        text = f"error status unavailable ({type(e).__name__})"
        if text != self._smooth_p_text_v:
          cloudlog.exception("toggles: no status for DisableSmoothSpeedControl")
        self._smooth_p_text_v = text
    return "\n\nStatus: " + self._smooth_p_text_v

  def _brake_lamp_suffix(self) -> str:
    """Status under Disable Smoother Brake Lights, re-read at most every 2 s. A greyed row has no status."""
    if self._grey_reason.get("DisableFordSmootherBrakeLights"):
      return ""
    now = time.monotonic()
    if now - self._brake_lamp_read_at > 2.0:
      self._brake_lamp_read_at = now
      try:
        disabled = strict_param_bool(self._params, "DisableFordSmootherBrakeLights")
        self._brake_lamp_text_v = brake_lamp_status_text(disabled, ui_state.started, Params("/dev/shm/params").get("FordLatStatus"),
                                                         time.monotonic())
      except Exception as e:  # the status line must not take the UI down
        text = f"error {e}"
        if text != self._brake_lamp_text_v:
          cloudlog.exception("toggles: no status for DisableFordSmootherBrakeLights")
        self._brake_lamp_text_v = text
    return "\n\nStatus: " + self._brake_lamp_text_v

  def _auto_start_suffix(self) -> str:
    """Status under Disable Auto Start, re-read at most every 2 s. A greyed row has no status."""
    if self._grey_reason.get("DisableAutoStart"):
      return ""
    now = time.monotonic()
    if now - self._auto_start_read_at > 2.0:
      tapped = self._auto_start_read_at < 0.
      self._auto_start_read_at = now
      try:
        disabled = strict_param_bool(self._params, "DisableAutoStart", "auto start is off")
        self._auto_start_text_v = auto_start_status_text(disabled, ui_state.started, Params("/dev/shm/params").get("StopGoStatus"),
                                                         time.monotonic(), tapped)
      except Exception as e:  # the status line must not take the UI down
        text = f"error {e}"
        if text != self._auto_start_text_v:
          cloudlog.exception("toggles: no status for DisableAutoStart")
        self._auto_start_text_v = text
    return "\n\nStatus: " + self._auto_start_text_v

  def _keep_safe_suffix(self) -> str:
    """Status under Keep Very Safe Distance Behind Cars, re-read at most every 2 s. A greyed row has no status."""
    if self._grey_reason.get("KeepSafeStopDistance"):
      return ""
    now = time.monotonic()
    if now - self._keep_safe_read_at > 2.0:
      self._keep_safe_read_at = now
      try:
        self._keep_safe_text_v = "on" if strict_param_bool(self._params, "KeepSafeStopDistance", "the truck does not stop nearer") else "off, stops nearer"
      except Exception as e:  # the status line must not take the UI down
        text = f"error {e}"
        if text != self._keep_safe_text_v:
          cloudlog.exception("toggles: no status for KeepSafeStopDistance")
        self._keep_safe_text_v = text
    return "\n\nStatus: " + self._keep_safe_text_v

  def _steady_suffix(self) -> str:
    """Status under Disable Steady Following, re-read at most every 2 s. A greyed row has no status."""
    if self._grey_reason.get("DisableSteadyFollowing"):
      return ""
    now = time.monotonic()
    if now - self._steady_read_at > 2.0:
      self._steady_read_at = now
      try:
        self._steady_text_v = "on, no steady following" if strict_param_bool(self._params, "DisableSteadyFollowing", "no steady following") else \
                              "off, steady following"
      except Exception as e:  # the status line must not take the UI down
        text = f"error {e}"
        if text != self._steady_text_v:
          cloudlog.exception("toggles: no status for DisableSteadyFollowing")
        self._steady_text_v = text
    return "\n\nStatus: " + self._steady_text_v

  def _jetlink_text(self) -> str:
    """Status under the Jetlink toggle, re-read at most every 2 s."""
    now = time.monotonic()
    if now - self._jetlink_read_at > 2.0:
      self._jetlink_read_at = now
      try:
        self._jetlink_text_v = jetlink.ui_text(ui_state.started, self._params)
      except Exception as e:  # any error of Jetlink's: it must not take the UI down
        text = f"error status unavailable ({type(e).__name__}: {e})"
        if text != self._jetlink_text_v:
          cloudlog.exception("toggles: no Jetlink status")
        self._jetlink_text_v = text
    return self._jetlink_text_v

  def _ford_bit_status(self, param: str, bit: int, opt_out: bool = False) -> tuple[str, str]:
    """lkafwd2pnw / lanechgui2pnw: the toggle against the live panda safety param of this drive, re-read at most every 2 s."""
    now = time.monotonic()
    read_at, status = self._ford_bit_text.get(param, (-1e9, ("", "")))
    if now - read_at > 2.0:
      sm = ui_state.sm
      states = list(sm["pandaStates"]) if sm.alive["pandaStates"] and sm.valid["pandaStates"] else None
      try:
        wanted = self._params.get_bool(param) != opt_out
        if opt_out and self._grey_reason.get(param):
          wanted = False  # another car: the feature is not wanted there, but a live bit or a dead panda must still show
        status = lka_fallback_status(wanted, ui_state.started, states, bit)
      except UnknownKeyName as e:
        status = ("error", f"error status unavailable ({e})")
      self._ford_bit_text[param] = (now, status)
    return status

  def _lka_fallback_status(self) -> tuple[str, str]:
    return self._ford_bit_status("AllowFordLkaFallback", FORD_SAFETY_LKA_FALLBACK)

  def _lka_fallback_text(self) -> str:
    return self._lka_fallback_status()[1]

  def _lka_fallback_title_suffix(self) -> str:
    word = self._lka_fallback_status()[0]
    return f" - {word}" if word else ""

  def _lane_change_display_status(self) -> tuple[str, str]:
    """(title word, text) of the DISPLAY, not of the switch."""
    return self._ford_bit_status("DisableFordLaneChangeDisplay", FORD_SAFETY_LANE_CHANGE_UI, opt_out=True)

  def _lane_change_display_title_suffix(self) -> str:
    word = self._lane_change_display_status()[0]
    if not word or not ui_state.started:  # offroad nothing runs: no word next to an untouched default
      return ""
    return f" - display {'on' if word == 'active' else word}"  # "No ... - active" would read as disabled

  def _tailscale_title_suffix(self) -> str:
    word = ts_status.title_word(self._tailscale_text())
    return f" - {word}" if word else ""

  def _update_state(self):
    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      if personality != ui_state.personality and ui_state.started:
        self._long_personality_setting.action_item.set_selected_button(personality)
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()

    # TODO: make a param control list item so we don't need to manage internal state as much here
    # refresh toggles from params to mirror external changes
    for param in self._toggle_defs:
      self._toggles[param].action_item.set_state(self._params.get_bool(param))

    # these toggles need restart, block while engaged or steering only. Asked at every frame
    for toggle_def in self._toggle_defs:
      if self._toggle_defs[toggle_def][3] and toggle_def not in self._locked_toggles:
        self._toggles[toggle_def].action_item.set_enabled(lambda: not ui_state.in_control)

    # 3pnwtest: apply the per-feature overrides AFTER the generic refresh/engaged loops so they win
    # (Gemini-reviewed: otherwise the refresh loop clobbers a forced state). ces2xnor: CES replaces the
    # Experimental Mode toggle; CES + the longitudinal personality only apply when openpilot controls
    # longitudinal — grey out (and force off) otherwise (symmetric enable/disable).
    ces_long_ok = ui_state.CP is not None and ui_state.has_longitudinal_control
    self._long_personality_setting.action_item.set_enabled(ces_long_ok)
    # light-ces-gentle/icbm2pnw: the CES Mode selector is usable wherever CES can act — planner via
    # op-long, or ICBM via stock-ACC buttons (capability view, not fingerprint checks — pnw_vehicle).
    # live_op_long: persistent CP lags a session behind the Alpha Long toggle (see pnw_vehicle)
    veh = PnwVehicle(ui_state.CP, live_op_long=ui_state.has_longitudinal_control)
    self._personality_text = "LongitudinalPersonality" + ("TruckGap" if veh.truck_gap else "DialGap" if veh.dial_gap else "")
    if "CESMode" in self._toggles:
      self._toggles["CESMode"].action_item.set_enabled(ces_long_ok or veh.ces_shadow)
    # speedadjust2pnw: acts via the longitudinal planner cap, so it only has EFFECT under op-long
    # (no stock-ACC/ICBM path yet). Driver directive 2026-07-19: never grey this selector — the
    # driver wants the switch always operable; on stock ACC the selection is simply inert until a
    # speedadjust ICBM path exists (pending work).
    if "AutoSpeedReduce" in self._toggles:
      self._toggles["AutoSpeedReduce"].action_item.set_enabled(True)

    # mapdstate2pnw: "Refresh this location map" is greyed out (inactive) UNLESS the current GPS fix
    # is already covered by a downloaded map — inverted from the old "Get map for this location"
    # logic, since there's nothing to refresh where nothing has been downloaded yet. MapForLocationCovered
    # is written by system/mapd/mapd_configd.py's `map_here` (has_fix AND tileLoaded — NOT just
    # "no fix", which used to make this button enabled with no fix at all; bug fixed 2026-08-15).
    # It enables only when we're somewhere already covered, so the driver can force a fresh
    # re-download of that region's map.
    # fordtsr2pnw: operable only on a car whose camera reports the limit (PnwVehicle.camera_speed_limit). DISPLAY ONLY --
    # no put_bool, for the shared-device reason spelled out under the angle-steering clamp below: on the Tesla this
    # greys it, and the driver's Lightning setting is left exactly as he set it.
    # toggles2pnw: every car-specific pnw toggle is greyed (never hidden) through ONE table, CAR_GATED, with a reason in its
    # description. DISPLAY ONLY -- no put_bool, for the shared-device reason spelled out under the angle-steering clamp
    # below: ONE device moves between the Tesla and the Lightning, so on the other car this greys the row and the
    # setting is left exactly as the driver set it. Unknown car: all enabled (car_gate). The rows with no extra logic
    # (coop steer, camera speed limit, EverDrive) are fully handled here; Nudge / Brake / Angle take their car half from
    # the same table below and keep their own forcing.
    car_ok = {}
    for param in CAR_GATED:
      car_ok[param], self._grey_reason[param] = car_gate(veh, param)
    self._ford_bit_text.clear()  # the car may have changed
    for param in ("DisableCoopSteer", "TeslaCommaOverridesFsd", "DisableFordSignSpeedLimit", "DisableEverDrive", "DisableMapdCarGps",
                  "DisableSharpTurnHandsAlert", "DisableModelLeadPrediction", "AllowFordLkaFallback", "DisableFordLaneChangeDisplay",
                  "DisableGasSpeedHold", "DisableSetSpeedAssist", "DisableSmoothSpeedControl", "DisableFordSmootherBrakeLights",
                  "DisableAutoStart", "KeepSafeStopDistance", "DisableSteadyFollowing", "StartInAutomaticMode",
                  "DisableFordConvenience", "DisableFullStop"):
      if param in self._toggles:
        self._toggles[param].action_item.set_enabled(car_ok[param])

    if "DisableJetlink" in self._toggles:  # asked at every frame, not only when the panel opens: the switch restarts openpilot
      self._toggles["DisableJetlink"].action_item.set_enabled(lambda: car_ok["DisableJetlink"] and jetlink_restart_block(ui_state.sm) is None)

    if "RefreshLocationMap" in self._toggles:
      covered = self._params.get_bool("MapForLocationCovered")
      self._toggles["RefreshLocationMap"].action_item.set_enabled(covered)

    # auto2pnw / toggles-invert2pnw: Nudge for Lane Change support comes from the capability view —
    # grey out (and force ON, i.e. "nudge required") elsewhere, since nudgeless is impossible there.
    # No Disengage on Braking is unsupported here on every car — always greyed off.
    nudgeless_ok = car_ok["NudgeForLaneChange"]
    if "NudgeForLaneChange" in self._toggles:
      self._toggles["NudgeForLaneChange"].action_item.set_enabled(nudgeless_ok)
      if not nudgeless_ok:
        self._toggles["NudgeForLaneChange"].action_item.set_state(True)
    # mads2pnw: "Disengage on brake" is INVERTED — OFF means "keep steering through the brake".
    # It is only operable when BOTH:
    #   * this car has the mads_lateral capability (PnwVehicle; today the Lightning), and
    #   * PandaMadsSafety says the panda CURRENTLY FLASHED carries controls_allowed_lateral.
    # The panda gate is the safety-critical half. With a stock panda, "OFF" would be the exact
    # half-state the removed NoDisengageOnBrake toggle used to CREATE (nobrakekey2pnw), so
    # grey it and paint it ON (stock). DISPLAY ONLY — deliberately no put_bool, for the same
    # shared-device reason spelled out under the angle-steering clamp below: this is ONE physical
    # device moved between the Tesla and the Lightning, and persisting a clamp would silently
    # change the driver's Lightning setting. The REAL forcing lives in card.py, which sends
    # alternativeExperience=0 whenever either condition fails.
    if "DisengageOnBrake" in self._toggles:
      mads_ok = car_ok["DisengageOnBrake"] and self._params.get_bool("PandaMadsSafety")
      self._toggles["DisengageOnBrake"].action_item.set_enabled(lambda: mads_ok and not ui_state.in_control)
      if not mads_ok:
        self._toggles["DisengageOnBrake"].action_item.set_state(True)  # stock: disengage on brake
    # madsresume2pnw: the auto-resume needs the SAME two things "Disengage on brake" needs (the
    # capability + a MADS-flashed panda) plus the stock-ACC button path, since there is no brake-
    # induced lateral-only state without MADS and no RESUME button to tap without stock ACC. Grey it
    # and paint it OFF (inert) otherwise. DISPLAY ONLY -- no put_bool, same shared-device reason as
    # the clamp above: ONE physical device moves between the Tesla and the Lightning and a persisted
    # clamp would silently rewrite the driver's Lightning setting.
    # angleenable / toggles-invert2pnw: Ford angle-primary lateral is only meaningful on the F-150
    # Lightning (the only car with the matching flashed 4-signal/angle-mode panda safety — capability
    # view, same stock_acc_buttons fingerprint basis icbm2pnw already uses for "this car is the
    # Lightning"). Grey out (and force ON, i.e. "no angle steering" display) everywhere else — DISPLAY
    # ONLY. Fable finding (2026-08-10, shared-device bug): this clamp must NEVER put_bool
    # NoFordAngleSteering. veh is derived from ui_state.CP, the last-fingerprinted car — on this
    # ONE physical device that is swapped between the Tesla and the Lightning, "not capable" simply
    # means "currently plugged into the Tesla." Persisting True here would permanently flip the
    # driver-facing default to "angle OFF" the next time the device is back in the Lightning, with
    # no way for the clamp itself to ever flip it back (it only ever forces True, never False). The
    # single source of truth is the every-boot re-sync in manager.manager_init(), which re-derives
    # the legacy FordAngleLateral mirror from NoFordAngleSteering on every boot and self-heals any
    # stray state. Clearing the inert legacy FordAngleLateral key here is still fine (harmless/inert
    # on a non-capable car, and the manager re-sync overwrites it on the next boot anyway).
    if "NoFordAngleSteering" in self._toggles:
      angle_ok = car_ok["NoFordAngleSteering"]
      self._toggles["NoFordAngleSteering"].action_item.set_enabled(lambda: angle_ok and not ui_state.in_control)
      if not angle_ok:
        self._toggles["NoFordAngleSteering"].action_item.set_state(True)
        if self._params.get_bool("FordAngleLateral"):
          self._params.put_bool("FordAngleLateral", False, block=True)

  def _render(self, rect):
    self._scroller.render(rect)

  def _toggle_callback(self, state: bool, param: str):
    # ces2xnor: ExperimentalMode toggle removed (replaced by CES). CES is a plain bool toggle —
    # no confirm dialog, no icon swap. Full Experimental is reachable via the top-right button.
    why = jetlink_restart_block(ui_state.sm) if param == "DisableJetlink" else \
          "openpilot or MADS is in control" if self._toggle_defs[param][3] and ui_state.in_control else None
    if why is not None:
      cloudlog.warning(f"toggles: {param} not switched: {why}")
      self._toggles[param].action_item.set_state(not state)
      return
    self._params.put_bool(param, state, block=True)
    if param == "IsMetric":
      self._update_toggles()   # ui_state.is_metric at once, not at its next 5 Hz read
    self._ford_bit_text.pop(param, None)  # lkafwd2pnw / lanechgui2pnw: show the new state at once, not up to 2 s later
    self._smooth_p_read_at = -1e9  # wheelnoise2pnw: the same
    self._brake_lamp_read_at = -1e9  # brakelamp2pnw: the same
    self._auto_start_read_at = -1e9  # autostart2pnw: the same
    self._keep_safe_read_at = -1e9  # stopnear2pnw: the same
    self._steady_read_at = -1e9  # followgap2pnw: the same
    self._jetlink_read_at = -1e9  # jltoggle2pnw: the same
    # angleenable / toggles-invert2pnw: NoFordAngleSteering is the driver-facing opt-out toggle, but
    # the actual behavioral gate lives in the opendbc submodule (opendbc_repo/opendbc/car/pnw_vehicle.py,
    # a SEPARATE repo on pnw-opendbc's master-pnw branch) which still reads the LEGACY FordAngleLateral
    # key directly and cannot be edited from this branch. Write-through-mirror it here (inverted) on
    # every change so the toggle keeps working correctly without an opendbc change; see the
    # FordAngleLateral/NoFordAngleSteering comments in params_keys.h. Delete this mirror once
    # pnw-opendbc master-pnw reads NoFordAngleSteering directly.
    if param == "NoFordAngleSteering":
      self._params.put_bool("FordAngleLateral", not state, block=True)
    if self._toggle_defs[param][3]:
      self._params.put_bool("OnroadCycleRequested", True, block=True)

  def _set_longitudinal_personality(self, button_index: int):
    self._params.put("LongitudinalPersonality", button_index, block=True)

  def _set_rain_mode(self, button_index: int):
    # rain2pnw: 0=None, 1=Light, 2=Heavy. Read live by the VTSC/ICBM controllers each ~1 Hz via
    # PnwVehicle.set_rain_tier — no restart needed (a mid-drive change takes effect within ~1 s).
    self._params.put("RainMode", button_index, block=True)

  def _set_speedadjust_mode(self, button_index: int):
    # speedadjust2pnw: 0=Off, 1=Police, 2=Police+Limits. Read live by SpeedAdjustController in the
    # longitudinal planner each ~1 Hz — no restart needed (a mid-drive change takes effect within ~1 s).
    self._params.put("AutoSpeedReduce", button_index, block=True)

  def _set_dm_mode(self, button_index: int):
    # dmroad2pnw: 0=Off (Default: standard timeouts + fork recovery), 1=Highway (relaxed on freeway/divided-2-lane), 2=Relaxed (everywhere).
    # Read live by selfdrive/monitoring/helpers.py; no restart needed (picked up ~1 Hz).
    self._params.put("DmMode", button_index, block=True)

  def _set_ces_mode(self, button_index: int):
    # light-ces-gentle: CESMode is the source of truth (0=Off, 1=Light, 2=Standard). Mirror the legacy
    # bool ConditionalExperimentalSwitching (== CESMode > 0) so any back-compat reader agrees.
    self._params.put("CESMode", button_index, block=True)
    self._params.put_bool("ConditionalExperimentalSwitching", button_index > 0, block=True)
