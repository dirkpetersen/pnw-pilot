#pragma once

#include <string>
#include <unordered_map>

#include "openpilot/cereal/gen/cpp/log.capnp.h"

inline static std::unordered_map<std::string, ParamKeyAttributes> keys = {
    {"AccessToken", {CLEAR_ON_MANAGER_START | DONT_LOG, STRING}},
    {"AdbEnabled", {PERSISTENT, BOOL}},
    {"AlwaysOnDM", {PERSISTENT, BOOL}},
    {"AlwaysOnDMLock", {PERSISTENT, BOOL}},
    {"ApiCache_FirehoseStats", {PERSISTENT, JSON}},
    {"AssistNowToken", {PERSISTENT, STRING}},
    {"AthenadPid", {PERSISTENT, INT}},
    {"AthenadUploadQueue", {PERSISTENT, JSON}},
    {"AthenadRecentlyViewedRoutes", {PERSISTENT, STRING}},
    {"BootCount", {PERSISTENT, INT}},
    {"CalibrationParams", {PERSISTENT, BYTES}},
    {"CalibrationCar", {PERSISTENT, STRING}},  // calswap2pnw: carFingerprint the current calibration belongs to; a mismatch on a real fingerprint forces a full recalibration (device moved between cars).
    {"CameraDebugExpGain", {CLEAR_ON_MANAGER_START, STRING}},
    {"CameraDebugExpTime", {CLEAR_ON_MANAGER_START, STRING}},
    {"CarBatteryCapacity", {PERSISTENT, INT}},
    {"CarParams", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BYTES}},
    {"CarParamsCache", {CLEAR_ON_MANAGER_START, BYTES}},
    {"CarParamsPersistent", {PERSISTENT, BYTES}},
    {"CarParamsPrevRoute", {PERSISTENT, BYTES}},
    {"CompletedTrainingVersion", {PERSISTENT, STRING, "0"}},
    {"ControlsReady", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"CurrentBootlog", {PERSISTENT, STRING}},
    {"CurrentRoute", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"DisableDriverCameraIR", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"DisableLogging", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"DisablePowerDown", {PERSISTENT, BOOL}},
    {"DisableUpdates", {PERSISTENT, BOOL}},
    {"DisengageOnAccelerator", {PERSISTENT, BOOL, "0"}},
    {"DongleId", {PERSISTENT, STRING}},
    {"DoReboot", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DoShutdown", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DoUninstall", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DriverTooDistracted", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"DriverLockoutCount", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, INT, "0"}},
    {"AlphaLongitudinalEnabled", {PERSISTENT | DEVELOPMENT_ONLY, BOOL}},
    {"FirmwareQueryDone", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"ForcePowerDown", {PERSISTENT, BOOL}},
    {"GitBranch", {PERSISTENT, STRING}},
    {"GitCommit", {PERSISTENT, STRING}},
    {"GitCommitDate", {PERSISTENT, STRING}},
    {"GitDiff", {PERSISTENT, STRING}},
    {"GithubSshKeys", {PERSISTENT, STRING}},
    {"GithubUsername", {PERSISTENT, STRING}},
    {"GitRemote", {PERSISTENT, STRING}},
    {"GsmApn", {PERSISTENT, STRING}},
    {"GsmMetered", {PERSISTENT, BOOL, "1"}},
    {"GsmRoaming", {PERSISTENT, BOOL}},
    // network2xnor: perpetual tethering + priority-wifi arbitration (default OFF / blank)
    {"TetheringEnabled", {PERSISTENT, BOOL, "0"}},
    {"TetheringPriorityWifi", {PERSISTENT, STRING, ""}},
    // netcosttier2pnw: KILL SWITCH for the network cost ladder (tiers 1 and 2 -- other saved wifi in
    // range, ranked unmetered before unknown before metered). Default 0 = the ladder is ON, which is
    // the driver's explicit request ("the tethering network should be the lowest priority if another
    // wifi connection is available because the tethering network is the most expensive network").
    // INVERTED POLARITY so the key itself still defaults to "0", same idiom as DisableLaneCentering.
    // Set it to 1 to fall back to the old binary behaviour -- a configured priority network, or our
    // own hotspot, nothing in between -- without a deploy. A network feature that can hold the radio
    // needs a revert that works from an SSH session, because the failure mode is losing the network.
    {"DisableNetworkCostLadder", {PERSISTENT, BOOL, "0"}},
    // netscanpin2pnw: the network the driver last picked BY HAND in Settings, as {"ssid": str, "ts": float}.
    // Written by the UI's WifiManager on every human join (saved-network tap AND password entry); read by
    // network_arbiterd, which treats that SSID as PINNED -- the cost ladder will not move the driver off it
    // while it is the active, usable network. The arbiter never writes it: a pin ends by the arbiter's own
    // judgement of the (ssid, ts) it last saw, so a new pick racing an ending pin cannot be clobbered.
    // CLEAR_ON_MANAGER_START: a pin never survives a reboot. Driver, 2026-09-13: "if you can identify that a
    // handpicked Wi-fi was selected then we want that to stick."
    {"WifiManualPick", {CLEAR_ON_MANAGER_START, JSON}},
    {"TetheringHomeLocation", {PERSISTENT, STRING}},  // network2xnor: GPS [lat,lon] of the priority WiFi (auto-learned) -> geo-gate scanning (LEGACY single-home; migrated into TetheringPriorityNetworks)
    {"TetheringPriorityNetworks", {PERSISTENT, STRING}},  // network2xnor: JSON list of {label,ssid,lat,lon,portal} priority WiFi networks (multi-location + captive-portal)
    {"HardwareSerial", {PERSISTENT, STRING}},
    {"HasAcceptedTerms", {PERSISTENT, STRING, "0"}},
    {"InitialCruiseSpeedKph", {PERSISTENT, INT, "40"}},
    {"InstallDate", {PERSISTENT, TIME}},
    {"IsDriverViewEnabled", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsEngaged", {PERSISTENT, BOOL}},
    {"IsLdwEnabled", {PERSISTENT, BOOL}},
    {"IsLiveStreaming", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"IsMetric", {PERSISTENT, BOOL}},
    {"IsOffroad", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsRhdDetected", {PERSISTENT, BOOL}},
    {"IsReleaseBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsTestedBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"JoystickDebugMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LanguageSetting", {PERSISTENT, STRING, "en"}},
    {"LastAthenaPingTime", {CLEAR_ON_MANAGER_START, INT}},
    {"LastGPSPosition", {PERSISTENT, BYTES}},
    {"LastGPSPositionPnw", {CLEAR_ON_MANAGER_START, STRING}},  // port0113: our JSON text of the fix (was LastGPSPosition, which is upstream's bytes now). Only in /dev/shm/params, writer mapd_configd
    // mapd2pnw: settings store for the official pfeiferj mapd v2.0.6 binary (JSON; the binary
    // reads/writes this directly and reloads it on a mapdIn reloadSettings message).
    {"MapdSettings", {PERSISTENT, JSON}},
    // mapdcargps2pnw: relay the GPS fix mapd_configd already SELECTED (truck CAN fix or comma modem
    // fix) onto gpsLocationExternal, so the mapd binary navigates from the same position as the rest
    // of the system instead of always from the modem. mapd polls gpsLocationExternal first and LATCHES
    // to it for the life of the process -- it can never fall back. ON by default (Lightning: owner 2026-10-04, Tesla HW3: teslagps2pnw);
    // this is the opt-OUT (Disable Car GPS for Maps). Only with PnwVehicle.car_gps; on another car it is not even read.
    {"DisableMapdCarGps", {PERSISTENT, BOOL, "0"}},
    // mapd2xnor: keys used by the pfeiferj mapd binary + mapd_manager (OSM speed limits + map curve)
    {"MapSpeedLimit", {PERSISTENT, STRING}},
    {"NextMapSpeedLimit", {PERSISTENT, JSON}},  // limitahead2pnw: mapd_configd bridges mapdOut.nextSpeedLimit as {"sl": m/s (0 = none), "d": m, "ts": monotonic} to the /dev/shm mem store; speedadjust reads it at ~1 Hz
    {"RoadName", {PERSISTENT, STRING}},
    {"WayRef", {PERSISTENT, STRING}},        // location2pnw: mapd road ref (e.g. "I 5") bridged to mem params
    {"RoadContext", {PERSISTENT, STRING}},   // location2pnw: mapd road class 'freeway'|'city'|'unknown' (freeway-gate)
    {"MapOneWay", {PERSISTENT, STRING}},      // dmroad2pnw: mapd oneWay bridged to mem params ("1"/"0"); with MapLanes -> divided-multilane detect
    {"MapLanes", {PERSISTENT, STRING}},       // dmroad2pnw: mapd lane count bridged to mem params (int as string; 0 = unknown)
    // mapd220-2pnw PHASE 1: mapd v2.2.0 mapdOut fields (@24-@26) bridged to mem params; telemetry/
    // observation only, no consumer reads these yet (see docs/MAPD-V220-UPGRADE.md).
    {"MapHighwayClass", {PERSISTENT, STRING}},          // HighwayClass enum name, e.g. "motorway"
    // nudgelesshighway2pnw: monotonic write-timestamp (seconds, as string) mapd_configd stamps alongside
    // MapHighwayClass -- desire_helper.py's freeway/city auto-lane-change gate rejects the class as
    // unknown once this ages past its freshness window, so a dead/stalled mapd can't latch a stale
    // freeway reading. Mem-only (tmpfs /dev/shm/params); never touched by the on-disk clear_all() passes.
    {"MapHighwayClassTs", {PERSISTENT, STRING}},
    {"MapWayId", {PERSISTENT, STRING}},                 // OSM way id (int64 as string)
    {"MapWaySel", {PERSISTENT, STRING}},                // waysel2pnw: mapd waySelectionType --
                                                        //   current/predicted/possible/extended/fail
    {"MapWayOffset", {PERSISTENT, STRING}},             // waysel2pnw: metres off the selected way centre
    {"MapConditionalSpeedLimit", {PERSISTENT, STRING}}, // raw OSM maxspeed:conditional text; "" = none
    {"MapDownloadStatus", {CLEAR_ON_MANAGER_START, STRING}},  // mapd2pnw: live OSM DB download state ("OK"/"downloading X/Y"/"incomplete X/Y"/"none") for the debug overlay (updates ~1Hz -> not PERSISTENT)
    {"OsmDbUpdatesCheck", {PERSISTENT, BOOL}},
    {"OsmDownloadedDate", {PERSISTENT, STRING}},
    {"OsmLocationName", {PERSISTENT, STRING}},
    {"OsmStateName", {PERSISTENT, STRING, "WA,OR,ID"}},  // mapd2xnor: 2-letter codes (binary STATE_BOXES key), NOT full names
    {"OsmLocal", {PERSISTENT, BOOL}},
    {"OsmAutoRequested", {PERSISTENT, BOOL}},
    {"OSMDownloadLocations", {PERSISTENT, JSON}},
    {"OSMDownloadBounds", {PERSISTENT, STRING}},
    {"MapTargetVelocities", {PERSISTENT, JSON}},
    {"ShowRoadName", {PERSISTENT, BOOL, "1"}},
    {"ShowSpeedLimit", {PERSISTENT, BOOL, "0"}},  // LEGACY (toggles-invert2pnw): superseded by NoSpeedLimitDisplay below. Kept registered only so manager_init()'s one-time migration can read an existing device's prior value; no code reads this key anymore.
    // toggles-invert2pnw: opt-out sibling of ShowSpeedLimit -- default OFF = NOT hidden, i.e. the
    // speed-limit display/warning is ON by default for a fresh install (same idiom as
    // DisableLaneCentering). manager_init() migrates an existing device's ShowSpeedLimit value into
    // this key once (see TogglesInvertedMigrated) so upgrading never flips anyone's live behavior.
    {"NoSpeedLimitDisplay", {PERSISTENT, BOOL, "0"}},
    // mapdstate2pnw: "Refresh this location map" — deletes the current region's downloaded tiles so
    // the GPS-driven auto-download (mapd_configd.py) re-fetches it fresh. Replaces the old on-demand
    // "Get map for this location" toggle now that coverage downloads itself automatically.
    {"RefreshLocationMap", {PERSISTENT, BOOL, "0"}},      // the toggle — ON deletes+re-arms the download for the current region
    {"MapForLocationCovered", {CLEAR_ON_MANAGER_START, BOOL}},   // mapd_configd.py writes True only when there IS a GPS fix AND it's already covered by a downloaded map (UI enables the Refresh toggle only then — no fix greys it out too)
    {"Offroad_OSMUpdateRequired", {CLEAR_ON_MANAGER_START, JSON}},  // mapd2xnor: OSM map download needed alert
    {"NudgelessLaneChange", {PERSISTENT, BOOL, "0"}},  // LEGACY (toggles-invert2pnw): superseded by NudgeForLaneChange below. Kept registered only so manager_init()'s one-time migration can read an existing device's prior value; no code reads this key anymore.
    // toggles-invert2pnw: opt-out sibling of NudgelessLaneChange -- default OFF = nudge NOT required,
    // i.e. lane changes are nudgeless by default for a fresh install (Tesla + F-150 Lightning; other
    // cars still require the wheel nudge regardless of this toggle, see desire_helper.py). manager_init()
    // migrates an existing device's NudgelessLaneChange value into this key once (see
    // TogglesInvertedMigrated) so upgrading never flips anyone's live behavior.
    {"NudgeForLaneChange", {PERSISTENT, BOOL, "0"}},
    // mads2pnw: INVERTED-POLARITY toggle, same idiom as DisableLaneCentering / NoFordAngleSteering.
    // Ships "0" (satisfying the default-OFF rule) and "0" is ALSO the new behaviour: OFF = openpilot
    // does NOT disengage lateral on brake (steering survives the brake press, MADS REMAIN_ACTIVE);
    // ON = stock behaviour (MADS DISENGAGE). The default is deliberate, not a slip.
    {"DisengageOnBrake", {PERSISTENT, BOOL, "0"}},
    // mads2pnw: does the PANDA CURRENTLY FLASHED actually carry the MADS controls_allowed_lateral
    // safety build? There is no honest runtime probe for this (see docs/pnw/MADS2PNW.md), so it is
    // an explicit, conservative, default-OFF declaration that the FLASH PROCEDURE tells the owner
    // to set. While it is 0, card.py sends alternativeExperience=0 (stock panda behaviour) and the
    // UI greys "Disengage on brake" forced to ON/stock. NEVER infer this from a fingerprint.
    {"PandaMadsSafety", {PERSISTENT, BOOL, "0"}},
    // madsresume2pnw: may openpilot tap the stock ACC's RESUME button once, on the driver's behalf,
    // after a brake press left MADS steering alone? This is SELF-ENGAGEMENT (lateral authority
    // unlocking a longitudinal re-engagement), so it is default OFF per this fork's rule and is the
    // driver's kill switch for the whole feature. Inert on any car without mads_resume, and inert
    // whenever madsState.available is false. See docs/pnw/MADSRESUME2PNW.md.
    // lanecenter2pnw: small bounded curvature trim toward lane-line center. Deliberately an OPT-OUT
    // (default "0" = NOT disabled = feature ON), the one exception to this fork's "new toggles
    // default OFF" rule — see selfdrive/controls/lib/lane_centering.py + toggles.py for why (the
    // correction is hard-clamped to a tiny curvature nudge, confidence-gated, releases smoothly,
    // and this toggle switches it off instantly). Tuning is a hot-reloaded JSON file, not a param.
    {"DisableLaneCentering", {PERSISTENT, BOOL, "0"}},
    // handsready2pnw: opt-OUT of the "Keep hands ready: sharp turn" alert (Lightning angle mode; ON by default). selfdrived re-reads it at 10 Hz (no restart).
    {"DisableSharpTurnHandsAlert", {PERSISTENT, BOOL, "0"}},
    {"DisableModelLeadPrediction", {PERSISTENT, BOOL, "0"}},  // lead2pnw: opt-out, the long MPC uses the model's lead accel
    // coopsteer2pnw: Tesla Raven cooperative steering (selfdrive/controls/lib/coopsteer_pnw.py). OPT-OUT, same
    // idiom as DisableLaneCentering (owner 2026-09-27: "enabling should be the default... default always means
    // that a toggle is disabled"): default "0" = NOT disabled = the car yields to the driver's push. Read by
    // controlsd at ~1 Hz, and an unreadable value means NO nudge (logged); only on a car with
    // PnwVehicle.coop_steer -- never read on the Lightning.
    {"DisableCoopSteer", {PERSISTENT, BOOL, "0"}},
    // fsdguard2pnw: Tesla Raven. Default "0" = the guard: openpilot engages only with stock Autosteer/FSD off (TACC only).
    // "1" = the comma engages whatever the car has selected (the behaviour before fsdguard2pnw). selfdrived re-reads it at 10 Hz.
    {"TeslaCommaOverridesFsd", {PERSISTENT, BOOL, "0"}},
    // angleenable: Ford angle-primary lateral (BluePilot bp-7.0 LateralAngleExt), F-150 Lightning only
    // (opendbc pnw_vehicle.angle_lat gates on four_signal_lat). toggles-invert2pnw: this key is now a
    // LIVE MIRROR, not the driver-facing toggle -- NoFordAngleSteering below is what the UI shows/writes.
    // The real behavioral gate is opendbc_repo/opendbc/car/pnw_vehicle.py (a SEPARATE repo, pnw-opendbc
    // master-pnw, consumed as a submodule) which still reads THIS key directly and cannot be edited from
    // this branch. toggles.py's _toggle_callback write-through-mirrors NoFordAngleSteering into this key
    // (inverted) on every change so the submodule keeps working correctly without modification; delete
    // this key + the mirror once pnw-opendbc master-pnw is updated to read NoFordAngleSteering directly.
    {"FordAngleLateral", {PERSISTENT, BOOL, "0"}},
    // toggles-invert2pnw: opt-out sibling of FordAngleLateral -- default OFF = angle steering NOT
    // disabled, i.e. angle-primary lateral is ON by default on a fresh F-150 Lightning install (same
    // idiom as DisableLaneCentering). This is the driver-facing toggle now; see the FordAngleLateral
    // mirror note above and toggles.py. manager_init() migrates an existing device's FordAngleLateral
    // value into this key once (see TogglesInvertedMigrated) so upgrading never flips anyone's live
    // behavior; a genuinely fresh install also seeds the legacy FordAngleLateral mirror to True there.
    {"NoFordAngleSteering", {PERSISTENT, BOOL, "0"}},
    {"FirehoseActive", {CLEAR_ON_MANAGER_START, BOOL, "0"}},  // connect2pnw: set by uploader while a pass-2 (video/rlog) transfer is in flight
    {"Pass1UploadActive", {CLEAR_ON_MANAGER_START, BOOL, "0"}},  // connect2pnw: set while pass-1 (qlog/qcam) uploads are making progress; sidebar shows GREEN (pass 1) vs BLUE (pass 2, FirehoseActive) per driver req 2026-07-09
    {"FirehoseSpeed", {CLEAR_ON_MANAGER_START, INT, "0"}},  // connect2pnw: Mbps of the in-flight pass-2 transfer; uploader publishes per completed HD file (~1/min); sidebar shows it next to CONNECT
    // uploadsdefault3pnw: opt-OUT of every upload of the user's data (drive files, device logs, swaglog forward, files that connect asks for,
    // locator ping, curve table report). 0 or unset = uploads run. The gate is uploader.uploads_on(). Replaces UploadMyDrives (default 0).
    {"DisableUploads", {PERSISTENT, BOOL, "0"}},
    {"UploadsWaiting", {CLEAR_ON_MANAGER_START, INT}},  // uploadsdefault3pnw: files that wait while DisableUploads is on; uploader writes, its row shows it
    {"DeferHDVideoUpload", {PERSISTENT, BOOL, "0"}},  // connect2pnw: hold fcamera/ecamera/dcamera uploads (qlog/rlog/qcam still flow); default OFF = unchanged behavior
    // connectsel2pnw: connect backend selector (ported from BluePilot 7.0 BPConnectBackend; comma option
    // removed, PNW self-hosted is the default, Custom URL added). Per-backend dongle-ID caches make
    // switching reversible: each backend issues its own dongle ID at registration, so the last-seen ID
    // is stashed per backend and swapped back in when returning. See common/connect_backend.py.
    {"ConnectBackend", {PERSISTENT, INT, "0"}},  // connectsel2pnw: 0=PNW self-hosted 1=Konik 2=Custom 3=Offline; 0/unset = unchanged behavior
    {"ConnectCustomUrl", {PERSISTENT, STRING}},  // connectsel2pnw: driver-entered https:// base URL for the Custom backend
    {"ConnectActiveBackend", {PERSISTENT, STRING}},  // connectsel2pnw: backend token DongleId currently belongs to ("custom:<hash>" for Custom)
    {"DongleIdCachePnw", {PERSISTENT, STRING}},  // connectsel2pnw: last dongle ID seen on the PNW backend
    {"DongleIdCacheKonik", {PERSISTENT, STRING}},  // connectsel2pnw: last dongle ID issued by Konik
    {"DongleIdCacheCustom", {PERSISTENT, STRING}},  // connectsel2pnw: JSON {sha256(url)[:16]: dongle_id} for Custom URLs
    {"OnPriorityNetwork", {CLEAR_ON_MANAGER_START, BOOL, "0"}},  // uploadgate2pnw: network_arbiterd sets True while joined to a priority (home) SSID; drive files upload ONLY there (uploadpref2pnw, owner 2026-12-26)
    {"GearPark", {CLEAR_ON_MANAGER_START, BOOL, "0"}},  // uploadgate2pnw: card's change-only "gear is in Park" flag; lets background procs gate on parked WITHOUT a 100Hz carState msgq sub (2026-07-13 commIssue lesson)
    {"SkipVideoWhenParked", {PERSISTENT, BOOL, "0"}},  // parkedvideo2pnw: skip writing fcamera/ecamera .hevc for any segment recorded while GearPark is set. The Lightning holds its ignition line live while parked/charging, so IsOnroad stays 1 and loggerd wrote ~145 MB/min of a stationary truck, pinning /data at the deleter threshold and evicting real drive footage. Gates ONLY the video writer -- rlog/qlog and segment rotation are untouched. Default OFF (no behaviour change); enable per-device.
    // parkedlog2pnw: sibling of SkipVideoWhenParked, for the bytes that gate does NOT stop. With
    // video skipped a parked/charging Lightning still wrote qcamera+qlog+rlog = ~13 MB EVERY MINUTE
    // (measured 2026-09-05: 58 segments/h, ~750 MB/h, ~18 GB/day in a driveway), of which rlog is
    // ~10 MB. With /data at 90% the upload queue could never drain -- uploaded counts went BACKWARDS
    // as the deleter cleared uploaded segments faster than uploads completed. When set, loggerd
    // writes ONLY the messages qlog would take while gearShifter == park, so rlog stays a valid,
    // parseable ~1 Hz breadcrumb of the charging session instead of a full-rate log of a stationary
    // truck. qcamera is deliberately untouched (starving it flushes stale parked frames into the
    // next driving segment's video -- see loggerd.cc). Rotation is time-based so nothing stalls.
    // Default OFF (no behaviour change); enable per-device, like its sibling above.
    {"ThinRlogWhenParked", {PERSISTENT, BOOL, "0"}},
    // parknorec2pnw: KILL SWITCH for "the device never records while the shifter is in Park" (driver
    // requirement 2026-09-05). Unset/0 = the gate is ON: once GearPark has read True for 30 s the
    // manager stops loggerd, so no route segment is written until the shifter leaves Park. 1 = record
    // in Park exactly as before (SkipVideoWhenParked / ThinRlogWhenParked still apply). Re-read every
    // manager tick, so it takes effect within a second over SSH with no deploy or restart.
    {"RecordWhileParked", {PERSISTENT, BOOL, "0"}},
    // cargps2pnw: the CAR's own GPS fix, published ~1 Hz by the ford carstate from the GWM's
    // APIMGPS messages on the camera bus (0x462/0x464) and logged as `car_gps` in ces_events
    // ALONGSIDE the device's own fix -- a side-by-side comparison channel, never a substitute.
    // Measured on-vehicle 2026-09-05: agreed with the device to 5.4 m, 31 sats, HDOP 0.4.
    // mapd_configd selects it for LastGPSPositionPnw while it is good. The Tesla HW3's carstate publishes
    // it too, from 0x3D8 and 0x2F8 (teslagps2pnw). On any other car the key never appears.
    {"CarGps", {CLEAR_ON_MANAGER_START, JSON}},
    {"SkipWideCameraUpload", {PERSISTENT, BOOL, "0"}},  // uploadprio2pnw: skip uploading the WIDE road camera (ecamera.hevc) in pass 2 -- half the video bytes of the pass-2 backlog. Skipped-not-marked (never xattr-stamped), so the files upload again as soon as this goes back off -- BUT note the deleter also stops counting ecamera as "un-uploaded" while this is on (uploadable_firehose_files), which is the point (it frees those segments for reclaim), so under disk pressure some skipped ecamera files will have been deleted by then. Destruction of any never-uploaded firehose file is still logged at ERROR. Unlike DeferHDVideoUpload, which is a temporary hold and keeps its full deleter protection. Default OFF (no behaviour change).
    {"LastUploadError", {CLEAR_ON_MANAGER_START, STRING}},  // uploadretry2pnw: last hard upload failure (HTTP status/exc) for the CES overlay, change-only; removed on next success + on startup
    {"DmMode", {PERSISTENT, INT, "0"}},  // dmroad2pnw: 3-way driver-monitoring timeout selector. 0=Off (stock strict everywhere), 1=Highway (900s pose/1800s phone on freeway or divided-2-lane, stock elsewhere), 2=Relaxed (10800s/3600s everywhere). Default OFF. Does NOT touch the glare knobs.
    // sleep2pnw: sleep detection is ON by default; this is the opt-OUT toggle (sleep then only logs to dmSleep telemetry).
    // SleepDetectionStatus is written by dmonitoringd (change-only) and shown under the toggle.
    {"DisableSleepDetection", {PERSISTENT, BOOL, "0"}},
    {"SleepDetectionStatus", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, STRING}},
    // lebowski2pnw: used by the master-snapshot modeld (usbgpu state); registration verbatim from commaai/master.
    // Without these, modeld crash-loops with UnknownKeyName at startup (caught in the port review).
    {"UsbGpuPresent", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"UsbGpuCompiled", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    // ces2xnor + light-ces-gentle: CES master + VTSC. CESMode is the 3-way source of truth; the bool is
    // kept for back-compat. (MapTargetVelocities already registered by mapd2pnw above.)
    {"ConditionalExperimentalSwitching", {PERSISTENT, BOOL, "0"}},  // ces2xnor: legacy master bool (back-compat; superseded by CESMode)
    {"CESMode", {PERSISTENT, INT, "0"}},  // light-ces-gentle: 3-way master 0=Off 1=Light(gentle) 2=Standard. Source of truth.
    {"AutoSpeedReduce", {PERSISTENT, INT, "0"}},  // speedadjust2pnw: 3-way auto cruise-speed reduction 0=Off 1=Police(ease to limit+5 ~30s ahead) 2=Police+Limits(also cap proportionally on a posted-limit drop). Reduce-only, op-long only, default OFF.
    {"LimitAheadMode", {PERSISTENT, INT, "1"}},  // limitahead2pnw: slow down AHEAD of a lower limit mapd announces (needs AutoSpeedReduce=2). 0=Off 1=Shadow (log what it would do, change nothing; DEFAULT) 2=Live.
    // teslalimit2pnw: the toggle of BOTH cars ("Disable Car Speed Limit"); the key keeps its old name so that no setting is lost. On the Tesla ON
    // switches its limit off completely, on the Lightning only while the map has a limit.
    // fordtsr2pnw / toggles2pnw: opt-OUT. The Lightning camera's traffic-sign speed limit (carState.cruiseState.speedLimitSign) is
    // weighed against the map limit in speedadjust BY DEFAULT; ON ignores the camera. Replaces FordSignSpeedLimit (default 1), which is
    // NOT registered any more and NOT migrated (it only ever held the default or a deliberate OFF; nothing reads it). With NO usable
    // map limit the camera is used regardless of this toggle. Read at ~1 Hz, no restart.
    {"DisableFordSignSpeedLimit", {PERSISTENT, BOOL, "0"}},
    {"DisableGasSpeedHold", {PERSISTENT, BOOL, "0"}},  // gashold2pnw: opt-OUT. Default: gas during a speed-limit slowdown (AutoSpeedReduce=2), released above it, holds that speed until the limit changes. PnwVehicle.gas_speed_hold cars only. Read at ~1 Hz, no restart.
    {"DisableSetSpeedAssist", {PERSISTENT, BOOL, "0"}},  // ssaactive2pnw: opt-OUT, default 0 = Set Speed Assist lifts the model's acceleration toward the set speed in Experimental (setspeed_shadow_pnw). Cars with openpilot longitudinal only. Read at ~1 Hz, no restart; unreadable = no lift.
    {"DisableSmoothSpeedControl", {PERSISTENT, BOOL, "0"}},  // wheelnoise2pnw: opt-OUT, default 0 = longcontrol smooths the P term on the Lightning with openpilot longitudinal (WHEELNOISE2PNW.md). Read at ~1 Hz, no restart
    {"DisableFordSmootherBrakeLights", {PERSISTENT, BOOL, "0"}},  // brakelamp2pnw: opt-OUT, default 0 = the Lightning with openpilot longitudinal slows gently with the motor alone. 1 = stock brake bit. Read at ~1 Hz by opendbc ford carcontroller, no restart
    {"DisableAutoStart", {PERSISTENT, BOOL, "0"}},  // autostart2pnw: opt-OUT, default 0 = a car with openpilot longitudinal starts by itself from a stop (AUTOSTART2PNW.md). Read at ~1 Hz by plannerd, no restart; unreadable = off
    {"KeepSafeStopDistance", {PERSISTENT, BOOL, "0"}},  // stopnear2pnw: opt-OUT, default 0 = the Lightning with openpilot longitudinal stops nearer behind a standing car, by the gap setting (STOPNEAR2PNW.md). Read at ~1 Hz by plannerd, no restart; unreadable = no near stop
    {"DisableSteadyFollowing", {PERSISTENT, BOOL, "0"}},  // followgap2pnw: opt-OUT, default 0 = the Lightning with openpilot longitudinal keeps a steady gap behind a moving car in Experimental (FOLLOWGAP2PNW.md). Read at ~1 Hz by plannerd, no restart; unreadable = off
    {"HideCESDebug", {PERSISTENT, BOOL, "0"}},  // ces2pnw (driver req 2026-07-10): hide the onroad CES debug overlay; default OFF = overlay shows
    {"RainMode", {PERSISTENT, INT, "0"}},  // rain2pnw (driver req 2026-07-12): 3-way wet-weather curve-slowdown selector. 0=None, 1=Light (3 mph slower in curves by default), 2=Heavy (5 mph). Applies to BOTH cars, same reduction. Magnitudes tunable in /data/pnw/rain.json. Default None.
    {"CESCurves", {PERSISTENT, BOOL, "1"}},   // ces2xnor: per-condition enable
    {"CESStops", {PERSISTENT, BOOL, "1"}},    // ces2xnor
    {"CESLowSpeed", {PERSISTENT, BOOL, "1"}}, // ces2xnor
    {"CESLead", {PERSISTENT, BOOL, "1"}},     // ces2xnor
    {"CESTurns", {PERSISTENT, BOOL, "0"}},    // ces2core2pnw: CES2 TURN condition (blinker + no lane-change intent < 55 mph, CEM F2). Default OFF for the first drives (study 5.2)
    {"Ces2Core", {PERSISTENT, BOOL, "0"}},    // ces2core2pnw: CES2 decision core LIVE (1) vs shadow-only (0, DEFAULT: v1 decides byte-identically, CES2 logs ces2* fields to ces_events)
    // ces2xnor: the driver's tap of this drive, 0=CES 1=Chill 2=Exp. expdefault3pnw: no default here, absent = no tap = the start value (read_ces_button)
    {"CESButtonState", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, INT}},
    {"DisableFullStop", {PERSISTENT, BOOL, "0"}},  // fullstop3pnw: opt-OUT, default 0 = no rolling stop, the car stops completely and then drives off slowly (FULLSTOP2PNW.md). Read at 1 Hz
    {"StartInAutomaticMode", {PERSISTENT, BOOL, "0"}},  // expdefault3pnw: opt-out, a drive starts in automatic (CES) and not in Experimental
    {"CESStatus", {CLEAR_ON_MANAGER_START, JSON}},  // ces2xnor: live telemetry (selfdrived -> UI overlay)
    {"IcbmTarget", {CLEAR_ON_MANAGER_START, JSON}}, // icbm2pnw: stock-ACC set-speed target (ces brain -> ford carcontroller executor), mem-param
    {"MadsResumeTarget", {CLEAR_ON_MANAGER_START, JSON}}, // madsresume2pnw: the bounded auto-resume OFFER (selfdrived brain -> ford carcontroller executor), mem-param. Shape {"dir":"res","ts":<heartbeat>,"eid":<episode id>,"set":<driver's captured set speed m/s>} -- DELIBERATELY a different shape and a different parser from IcbmTarget/SpeedAdjustTarget: a resume happens when cruise is OFF, a set-speed tap when it is ON, so neither may ever be read as the other.
    {"SpeedAdjustTarget", {CLEAR_ON_MANAGER_START, JSON}}, // speedadjust-exec2pnw: stock-ACC set-speed target for police/limit reduce-only caps (speedadjust brain -> ford carcontroller executor, arbitrated there against IcbmTarget), mem-param. Same {target,ceiling,ts,dir?} shape as IcbmTarget.
    {"FordLatStatus", {CLEAR_ON_MANAGER_START, JSON}}, // fordlatui2pnw: which lateral path is live (opendbc ford carcontroller -> UI mismatch warning), mem-param. Was previously UNREGISTERED (caught by the release-prep params check 2026-07-20) -- the UI read silently swallowed UnknownKeyName, so the mismatch warning was permanently dead.
    {"WheelRocker", {CLEAR_ON_MANAGER_START, JSON}}, // wheelbtnlog2pnw: driver wheel-button bits opendbc does not turn into ButtonEvents (Lightning cancel/resume rocker), card accdrop logger -> ces_pnw tick, mem-param. LOGGING ONLY.
    {"CurveBrain", {CLEAR_ON_MANAGER_START, JSON}}, // curvebrain2b2pnw: the shared curve brain's need for the Tesla VTSC (selfdrived -> plannerd), mem-param, ~4 Hz heartbeat {ts (monotonic), seq, mode, v, d, src, ev, a, k, row}; v null = no need. VTSC ignores an entry older than 1 s.
    {"VTSCStatus", {CLEAR_ON_MANAGER_START, JSON}}, // vtsc: live status (plannerd -> UI overlay). Gated on the CES toggle.
    {"LaneCenterStatus", {CLEAR_ON_MANAGER_START, JSON}}, // lanecenter2pnw telemetry: per-tick status (controlsd -> CES event logger), ~5 Hz. mem-param, /dev/shm/params, same pattern as VTSCStatus.
    {"SteerLimitStatus", {CLEAR_ON_MANAGER_START, JSON}}, // steerlimit-log2pnw telemetry: PURE OBSERVATION per-tick steering-limit status (curvLim/safeLim/angDes/angAct/angErr/sat/latDem/latMax/curvMax, plus steertele2pnw's latActive/angSat) (controlsd -> CES event logger), ~5 Hz. mem-param, /dev/shm/params, same pattern as LaneCenterStatus. See docs/STEERING-LIMITS.md.
    {"SpeedAdjustStatus", {CLEAR_ON_MANAGER_START, JSON}}, // satele2pnw telemetry: PURE OBSERVATION per-tick speedadjust internals (mode/sl/slRef/ratio/cap/out/vSet/lastSet/eng/polLatch/polSupp/polKey + `ovr`, the manual-override verdict) (plannerd -> CES event logger), ~5 Hz. mem-param, /dev/shm/params, same pattern as SteerLimitStatus.
    {"StopGoStatus", {CLEAR_ON_MANAGER_START, JSON}}, // stopgo2pnw telemetry: PURE OBSERVATION per-tick stop/launch forensics (plannerd -> CES event logger, ~5 Hz): eng/lAct/e2eStop/mpcA/mpcStop/stopHand/stopHandWhy. mem-param, same pattern as SpeedAdjustStatus.
    {"SteerEvent", {CLEAR_ON_MANAGER_START, JSON}}, // steerevent2pnw: edge-triggered flight-recorder burst (controlsd -> CES event logger), published ONLY on a rare steer-saturation/under-turn edge (a handful of times per drive), never at a steady rate. See docs/pnw/LANE-DEPARTURE-LOGGING-PROPOSALS.md Proposal 1.
    {"VtscMapCurves", {PERSISTENT, BOOL, "1"}},  // ces-i90-2pnw: fold pfeiferj map curve speeds into VTSC for earlier/sharper-curve braking (MTSC). Default ON (the new pfeiferj mapd is reliable; lean into the longer map horizon so braking + the 1-mph cue start BEFORE the curve); decel-limited + V_MIN-floored so even a wrong map speed can never slam.
    // everdrive2pnw: EverDrive auxiliary-charger input power + range, display-only, lower-right below the CES box.
    {"EverDriveStatus", {CLEAR_ON_MANAGER_START, JSON}},  // everdrive2pnw: mem-param the producer publishes at ~5 Hz ({ts,acKw,acSeen,rangeKm,effWhKm,effOk,socPct,vMs}). ABSENT is the NORMAL steady state on the Tesla and on a Lightning with no EverDrive fitted -- the producer publishes nothing until the EverDrive CAN message is actually received, so the UI must treat a missing key as "hide", never as an error. Registration is MANDATORY: an unregistered key raises UnknownKeyName and crash-loops the UI.
    {"BattStatus", {CLEAR_ON_MANAGER_START, JSON}},  // chargelog2pnw: mem-param, ~1 Hz from the car's carstate (opendbc battstatus_pnw.py): {ts, socPct, [chgKwh, dchgKwh, remKwh, fullKwh on the Tesla], why}. Read by the ces_events logger only. Registration is MANDATORY (UnknownKeyName otherwise).
    // everdrive2pnw / toggles-invert2pnw: opt-OUT visibility toggle, same idiom as DisableLocationServices
    // (the other lower-corner onroad info line, also shown by default). Default OFF = the box shows
    // whenever there IS EverDrive data. No migration entry: this key is new, it has no positive-sense
    // predecessor on any device, so TogglesInvertedMigrated does not apply to it.
    {"DisableEverDrive", {PERSISTENT, BOOL, "0"}},
    // lkafwd2pnw: opt-IN (owner 2026-12-20). ON = while openpilot is not steering, the panda forwards the camera's
    // Lane_Assist_Data1 so Ford's own lane keeping and lane-departure vibration work. Becomes Ford safety-param bit 0x2000
    // (opendbc ford/interface.py) at car init, so it takes effect at the next drive start. CAN FD Fords only.
    {"AllowFordLkaFallback", {PERSISTENT, BOOL, "0"}},
    // lanechgui2pnw: opt-OUT. Default 0 = openpilot shows its lane change on the cluster's own lane-change display (0x4D6). Becomes
    // Ford safety-param bit 0x4000 (opendbc ford/interface.py) at car init, so it takes effect at the next drive start. CAN FD Fords only.
    {"DisableFordLaneChangeDisplay", {PERSISTENT, BOOL, "0"}},
    // jltoggle2pnw: opt-OUT, the one toggle of Jetlink. OFF = with a computer on the USB-C port the big model drives when it is ready, inside the
    // rails of system/jetlink_pnw/switch.py. Stored across cars; the start lock there keeps it off on any car without PnwVehicle.jetlink. Read only
    // through enabled() in system/jetlink_pnw/adapter.py. The other two are Jetlink's records.
    {"DisableJetlink", {PERSISTENT, BOOL, "0"}},
    {"JetlinkProgress", {CLEAR_ON_MANAGER_START, JSON}},
    {"JetlinkSpec", {PERSISTENT, JSON}},
    // toggles2pnw: opt-OUT troubleshooting switch. ON = the comma transmits NOTHING on the Ford CAN bus that is not driving control
    // (today: the Pro Power Onboard re-arm, opendbc ford carcontroller via lightning_extra_pnw.ConvenienceGate). Default 0 = the
    // features run as before. Read by opendbc at ~1 Hz, no restart. Any future convenience TX (chime, tailgate, body comfort) MUST honour it.
    {"DisableFordConvenience", {PERSISTENT, BOOL, "0"}},
    // location2pnw: "Happening Ahead" display-only overlay (police/rest/EV). Never touches panda/safety/control.
    {"LocationServicesEnabled", {PERSISTENT, BOOL, "1"}},  // LEGACY (toggles-invert2pnw): superseded by DisableLocationServices below. Kept registered only so manager_init()'s one-time migration can read an existing device's prior value; no code reads this key anymore.
    // toggles-invert2pnw: opt-out sibling of LocationServicesEnabled -- default OFF = NOT disabled,
    // i.e. the "Happening Ahead" overlay is ON by default for a fresh install (same idiom as
    // DisableLaneCentering). manager_init() migrates an existing device's LocationServicesEnabled
    // value into this key once (see TogglesInvertedMigrated) so upgrading never flips anyone's live behavior.
    {"DisableLocationServices", {PERSISTENT, BOOL, "0"}},
    // toggles-invert2pnw: one-shot guard for manager_init()'s opt-out-toggle migration (NudgelessLaneChange
    // -> NudgeForLaneChange, FordAngleLateral -> NoFordAngleSteering, LocationServicesEnabled ->
    // DisableLocationServices, ShowSpeedLimit -> NoSpeedLimitDisplay). Set True the first time the
    // migration runs and never re-checked after -- a driver flipping a toggle post-migration must never
    // be silently re-flipped back by this code on a later boot.
    {"TogglesInvertedMigrated", {PERSISTENT, BOOL, "0"}},
    {"EvIncludeLevel2", {PERSISTENT, BOOL, "0"}},  // location2pnw: also surface slow Level 2 chargers (reads ev_other_chargers.geojson); default OFF
    {"DisableChargerPrices", {PERSISTENT, BOOL, "0"}},  // juiceprice2pnw: opt-OUT; ON = no charger prices, no price-drop banner, no price download
    {"LocationServices", {CLEAR_ON_MANAGER_START, JSON}},  // mem: JSON the daemon publishes for the lower-left overlay
    {"LastManagerExitReason", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastOffroadStatusPacket", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    {"LastAgnosPowerMonitorShutdown", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastPowerDropDetected", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastUpdateException", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastUpdateRouteCount", {PERSISTENT, INT, "0"}},
    {"LastUpdateTime", {PERSISTENT, TIME}},
    {"LastUpdateUptimeOnroad", {PERSISTENT, FLOAT, "0.0"}},
    // TODO: rename the Live* learner cache keys to match their Cereal services, with migration for persisted values.
    {"LiveDelay", {PERSISTENT, BYTES}},
    {"LiveParametersV2", {PERSISTENT, BYTES}},
    {"LivestreamEncoderBitrate", {CLEAR_ON_MANAGER_START | DONT_LOG, INT}},
    {"LivestreamRequestKeyframe", {CLEAR_ON_MANAGER_START | DONT_LOG, BOOL}},
    {"LiveTorqueParameters", {PERSISTENT | DONT_LOG, BYTES}},
    {"LocationFilterInitialState", {PERSISTENT, BYTES}},
    {"LateralManeuverMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LongitudinalManeuverMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LongitudinalPersonality", {PERSISTENT, INT, std::to_string(static_cast<int>(cereal::LongitudinalPersonality::STANDARD))}},
    {"NavigationEnabled", {PERSISTENT, BOOL, "0"}},
    {"NavDestination", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    {"NetworkMetered", {PERSISTENT, BOOL}},
    {"ObdMultiplexingChanged", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"ObdMultiplexingEnabled", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"Offroad_CarUnrecognized", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutBranch", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutModelError", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutNotDetected", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutOverheated", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutPcieUnavailable", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutUpdateFailed", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutUsbSlow", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ConnectivityNeeded", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ConnectivityNeededPrompt", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ExcessiveActuation", {PERSISTENT, JSON}},
    {"Offroad_Pairing", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_Recalibration", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_TemperatureTooHigh", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UnregisteredHardware", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UploadsIgnored", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UnuploadedDataDeleted", {CLEAR_ON_MANAGER_START, JSON}},  // deleterloss2pnw: deleter destroyed un-uploaded data
    {"Offroad_UpdateFailed", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_DriverMonitoringUncertain", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"OnroadCycleRequested", {CLEAR_ON_MANAGER_START, BOOL}},
    {"OpenpilotEnabledToggle", {PERSISTENT, BOOL, "1"}},
    {"PandaHeartbeatLost", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"PairingEmail", {PERSISTENT, STRING}},
    {"PairingProvider", {PERSISTENT, STRING}},
    {"PrimeType", {PERSISTENT, INT}},
    {"RecordAudio", {PERSISTENT, BOOL}},
    {"RecordFront", {PERSISTENT, BOOL}},
    {"RecordFrontLock", {PERSISTENT, BOOL}},  // for the internal fleet
    {"SecOCKey", {PERSISTENT | DONT_LOG, STRING}},
    {"Notifications", {PERSISTENT, JSON}},
    {"ShowDebugInfo", {PERSISTENT, BOOL}},
    {"RouteCount", {PERSISTENT, INT, "0"}},
    {"SnoozeUpdate", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"SshEnabled", {PERSISTENT, BOOL}},
    // tailscale2pnw / toggles2pnw: remote SSH over Tailscale is ENABLED BY DEFAULT (an unconfigured device with no auth
    // key file stays inert: no download, status "unconfigured"); this is the opt-OUT toggle. It replaces the old
    // TailscaleEnabled (default 0), which is NOT registered any more and NOT migrated: nothing reads it. TailscaleStatus is
    // written by system/tailscale/tailscale_pnw.py (change-only) and shown under the toggle in settings.
    {"DisableTailscale", {PERSISTENT, BOOL, "0"}},
    {"TailscaleStatus", {CLEAR_ON_MANAGER_START, STRING}},
    // curvedbpull2pnw: the device pulls the approved curve-DB table (system/curvedb/curvedb_updated.py). ON by default, so this is the
    // opt-OUT toggle. CurveDbAutoInstallStatus is the daemon's one-line state ("<text> @<epoch of last check>"), shown under the toggle.
    {"DisableCurveDbAutoInstall", {PERSISTENT, BOOL, "0"}},
    {"CurveDbAutoInstallStatus", {CLEAR_ON_MANAGER_START, STRING}},
    {"UbloxAvailable", {PERSISTENT, BOOL}},
    {"UpdateAvailable", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"UpdateFailedCount", {CLEAR_ON_MANAGER_START, INT}},
    {"UpdaterAvailableBranches", {PERSISTENT, STRING}},
    {"UpdaterCurrentDescription", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterCurrentReleaseNotes", {CLEAR_ON_MANAGER_START, BYTES}},
    {"UpdaterFetchAvailable", {CLEAR_ON_MANAGER_START, BOOL}},
    {"UpdaterNewDescription", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterNewReleaseNotes", {CLEAR_ON_MANAGER_START, BYTES}},
    {"UpdaterState", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterTargetBranch", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterLastFetchTime", {PERSISTENT, TIME}},
    {"UptimeOffroad", {PERSISTENT, FLOAT, "0.0"}},
    {"UptimeOnroad", {PERSISTENT, FLOAT, "0.0"}},
    {"ChestnutActive", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION | CLEAR_ON_IGNITION_ON, BOOL}},
    {"ChestnutLoading", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION | CLEAR_ON_IGNITION_ON, BOOL}},
    {"ChestnutRetry", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"Version", {PERSISTENT, STRING}},

    // port0113: keys that 0.11.1 registers and this base does not. They stay registered because clearAll() deletes the
    // file of every key that is not in this table, so the way back to 3devpnw would lose their value.
    // Our own, still used: ExperimentalMode (off = the planner uses only the MPC) and ExperimentalModeConfirmed.
    {"ExperimentalMode", {PERSISTENT, BOOL}},
    {"ExperimentalModeConfirmed", {PERSISTENT, BOOL}},
    // Dead here: nothing writes them, so a reader gets an old value without an error. test_params_keys_pnw.py fails on a reader.
    {"ApiCache_Device", {PERSISTENT, STRING}},
    {"IsOnroad", {CLEAR_ON_MANAGER_START, BOOL}},  // use IsOffroad (opposite value). PERSISTENT in 0.11.1, whose manager writes it at its start: here an old "1" must not stay
    {"IsTakingSnapshot", {CLEAR_ON_MANAGER_START, BOOL}},
    {"LiveParameters", {PERSISTENT, JSON}},
    {"Offroad_FastcapnpNotInUse", {CLEAR_ON_MANAGER_START, JSON}},  // fastcapnp3pnw: pycapnp is used in its place
    {"Offroad_IsTakingSnapshot", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_NeosUpdate", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_NoFirmware", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"PandaSomResetTriggered", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"PandaSignatures", {CLEAR_ON_MANAGER_START, BYTES}},
    {"RecordAudioFeedback", {PERSISTENT, BOOL, "0"}},
};
