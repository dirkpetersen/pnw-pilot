using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

# port0113: selfdrived's own state that upstream's SelfdriveState has no live field for (experimentalMode is deprecated there).
# Sent at 100 Hz, right after selfdriveState. Reuses the CustomReserved0 wire ID.
struct SelfdriveStatePnw @0x81c2f05a394cf4af {
  experimentalMode @0 :Bool;   # ExperimentalMode param and openpilotLongitudinalControl. false: the planner uses only the MPC (Chill)
}

struct CustomReserved1 @0xaedffd8f31e7b55d {
}

struct CustomReserved2 @0xf35cc4560bbf6ec2 {
}

struct CustomReserved3 @0xda96579883444c35 {
}

struct CustomReserved4 @0x80ae746ee2596b11 {
}

struct CustomReserved5 @0xa5cd762cd951a455 {
}

# jlswitch2pnw: modeld -> plannerd and selfdrived, never logged: whose speed is in the modelV2 of this frame, and while the big model fills modelV2
# (modelV2.big) what the small one sees, for the decisions that brake: there the more careful of the two counts (bigdrive3pnw).
# Sent right before it, at every frame, only on a car with Jetlink, and not when it is disabled
struct CustomReserved6 @0xf98d843bfd7004a3 {
  frameId @0 :UInt32;               # modelV2.frameId of that frame
  big @1 :Bool;                     # the big model steers and sets the speed. false also in a start by the small model, where modelV2.big is true
  confidence @2 :Float32 = nan;     # CustomReserved15.bigConfidence of the newest answer, also when big is false. NaN: no answer, or not known
  pathEnd @3 :Float32 = nan;        # stopnear2pnw: m, the end of the big model's path (T_IDXS[-1]) in that answer. NaN: no answer
  cutSmall @4 :Float32 = nan;       # m/s2, the small model's acceleration when it brakes harder than the big model. NaN: it does not
  # bigdrive3pnw: only with modelV2.big, else empty and NaN (then modelV2 is the small model's itself)
  smallConfidence @5 :Float32 = nan;   # as `confidence`, of the small model
  smallRate @6 :List(Float32);      # the small model's orientationRate.z, velocity.x and position.x at all 33 T_IDXS
  smallSpeed @7 :List(Float32);
  smallX @8 :List(Float32);
  smallLeads @9 :List(Float32);     # its leadsV3[0] and [1] at 0 s, for radard: prob, x, y, v, a, xStd, yStd, vStd of each
}

# jlswitch2pnw: jetlink_shadowd -> modeld, never logged: one answer of the big model
struct CustomReserved7 @0xb86e6369214c01c8 {
  answer @0 :CustomReserved15;
  path @1 :List(Float32);           # the big model's orientationRate.z at the first switch.PATH_POINTS of T_IDXS. Empty with a dropReason
  pathEnd @2 :Float32 = nan;        # stopnear2pnw: m, the end of its path. NaN with a dropReason
  modelV2 @3 :Data;                 # bigdrive3pnw: a serialized Event with the big model's whole modelV2, as its bytes: log.capnp cannot be imported here.
                                    # Empty with a dropReason. Until 2027-01-01 @3 to @5 were its path for VTSC; this message is never logged
}

# jlswitch2pnw: modeld's log of the choice between the big model (Jetlink) and the small one. NOTHING may read it to drive. drives = false: a
# DRY RUN (only in logs before 2026-12-27), the small model drives, modelV2 holds only its values. drives = true: modelV2.action holds the values of @4 to @6, and
# while the big model drives (modelV2.big) all of modelV2 is its own. In logs before 2027-01-01 only the first 0.8 s of modelV2.orientationRate.z were.
# At every change of source, reason or `held`, else at 5 Hz. docs/pnw/JLSWITCH2PNW.md.
# Its own message, not fields in CustomReserved15: that one comes from jetlink_shadowd, and msgq allows one publisher for each message
struct CustomReserved8 @0xf416ec09499d9d19 {
  frameId @0 :UInt32;               # modelV2.frameId of the frame this choice is for
  big @1 :Bool;                     # the source that drives (with drives = false: that WOULD drive)
  reason @2 :Text;                  # why not the big model; empty = big, or "start by ..." = big, but it only steers. "gave up: ...": it is over, or for 10 min. The last message always says it
  practice @3 :Text;                # not written since 2026-12-27. Not empty: a practice fault of the dry run
  curvature @4 :Float32;            # the result: after the braking of the small model and the fade
  acceleration @5 :Float32;
  shouldStop @6 :Bool;
  smallCurvature @7 :Float32;       # the small model's own
  smallAcceleration @8 :Float32;
  smallShouldStop @9 :Bool;
  bigCurvature @10 :Float32;        # of the last answer, used or not
  bigAcceleration @11 :Float32;
  bigShouldStop @12 :Bool;
  answerAge @13 :Int32;             # frameId - the answer's frameId: 0 same frame, 1 the frame before, -1000 no answer yet, or the last one had a dropReason
  jumpLatAccel @14 :Float32;        # at a change of source, m/s2: the step without the fade ...
  fadedLatAccel @15 :Float32;       # ... and with it. 0 when nothing changed
  jumpAccel @16 :Float32;
  fadedAccel @17 :Float32;
  sinceGoodMs @18 :Float32;         # at a change to the small model: time since the choice got its last new good answer
  changes @19 :UInt32;              # count: real changes from big to small in this drive, without the practice ones
  switchMs @20 :Float32;            # the longest time the choice took from modeld, since the message before
  submitMs @21 :Float32;            # early hand-over, this frame, ages from the frame's arrival: the small model was started ...
  warpMs @22 :Float32;              # ... the warped frame was seen ready (in steps of 0.3 ms) ...
  handedMs @23 :Float32;            # ... and was sent to jetlink_shadowd. 0 = not handed over early
  earlyMissed @24 :UInt32;          # count: frames the early hand-over did not send, so the late copy was tried
  newAnswer @25 :Bool;              # the answer to this frame was there. false: the last one was looked at again, and used if it may be held
  reused @26 :UInt32;               # count: frames that "big" stayed on such an old answer
  earlyStopped @27 :Bool;           # the early hand-over ended for this drive, the log says why
  drives @28 :Bool;                 # the result was published: always true since 2026-12-27. false: a dry run
  drove @29 :UInt32;                # one bit for each of the last 32 frames, this frame is bit 0: big. So each frame's source is known between two messages
  held @30 :Text;                   # "the small model brakes harder": its braking is in the result. Before 2027-01-01 the rail that held the big model: "lateral", "acceleration", or both
  waitMs @31 :Float32;              # the longest time the choice took before modelV2, since the message before. A part of @20, without @32
  answerWaitMs @32 :Float32;        # the longest time modelV2 waited for the big model's answer to its own frame, since the message before
  waitEndMs @33 :Float32;           # and the latest end of such a wait, after the camera's end of frame
  waits @34 :Bool;                  # false: that wait ended too late too often, no more of it in this drive
  droveWithoutPause @35 :UInt32;    # not written since 2026-12-27. A dry run: as @29, when nothing gives up
  gapFrames @36 :UInt32;            # frames in a row without an answer in time: the gap that ended at this frame, or that is still open. Each end is logged
  gapOpen @37 :Bool;
  gapReason @38 :Text;              # at its first frame: "answer late", "frame not handed over early", or the dropReason of customReserved15 (the link)
  heldByAge @39 :List(UInt32);      # @26 by the age of that answer: 1, 2, 3 and 4 frames
  pathLatAccel @40 :Float32;        # m/s2: the largest difference of the two models' paths (orientationRate x speed) in the first 0.8 s. The car steers with it. NaN: not compared
  waitPossible @41 :Bool;           # modeld could wait for an answer since the message before. @32 = 0 then means that each one was there already
}

# vtsc (ces2xnor): Vision Turn Speed Control decision, logged for drive analysis.
# Reuses the CustomReserved9 wire ID (@0xa1680744031fdb2d) — same slot, renamed.
struct VtscState @0xa1680744031fdb2d {
  enabled @0 :Bool;          # CES master toggle on + openpilotLongitudinalControl
  active @1 :Bool;           # currently capping below cruise (slowing for a curve)
  state @2 :Text;            # state machine: "idle" | "brake" | "hold" | "release"
  vCruise @3 :Float32;       # m/s, the set-cruise target VTSC may cap
  vTarget @4 :Float32;       # m/s, the applied cap (== vCruise when not slowing)
  vEgo @5 :Float32;          # m/s, vehicle speed
  apexDist @6 :Float32;      # m to the sharpest upcoming curve point (-1 if none)
  apexCurvature @7 :Float32; # 1/m at that point (0 if straight)
  vCurveSafe @8 :Float32;    # m/s, sqrt(A_LAT_TARGET / curvature) target through the curve
  timeToApex @9 :Float32;    # s, apexDist / vEgo (-1 if none)
  # bigcurve3pnw: the curves that the two driving models see; the lower speed counts (bigdrive3pnw). Logs of 2027-01-01 and before have a shadow
  # (visionActs false): there vTarget came from the small model, whatever these say
  visionActs @10 :Bool;             # the big model's curve takes part
  visionSource @11 :Text;           # whose curve counts: "small" | "big" | "hold" (the last one of a model that is out, before its apex); "" = off
  visionWhy @12 :Text;              # why the small model's path is not beside the big one's: smallDrives (it is modelV2's), noSmall, sourceUnknown, short, error; "" = it is, or off
  capSmall @13 :Float32 = nan;      # m/s, the speed that the small model's curve allows now, before penalties, limits and rates. NaN: no curve
  capBig @14 :Float32 = nan;        # the same for the big model's curve (also a held one)
  bigAge @15 :Float32 = nan;        # s, not written since 2027-01-01: customReserved8.answerAge
}

# mads2pnw / madsop2pnw: the openpilot-side view of the panda's parallel lateral authority
# (controls_allowed_lateral). Reuses the CustomReserved10 wire ID (@0xcb9fd56c7057593a) — same
# slot, renamed, exactly as VtscState/MapdOut did.
#
# This is the ONLY channel by which controlsd learns that lateral is still authorised while
# openpilot itself is disengaged. It is published by selfdrived every frame, next to
# selfdriveState, and is authoritative ONLY when `available` is true.
struct MadsState @0xcb9fd56c7057593a {
  # The ENABLE_MADS bit actually reached the panda this boot (car capability + PandaMadsSafety,
  # decoded from CarParams.alternativeExperience). False => this message carries no authority and
  # every consumer must fall back to selfdriveState. False on the Raven, and on the Lightning
  # until the panda is flashed and PandaMadsSafety is set by hand.
  available @0 :Bool;
  # Lateral authority is latched. Mirrors the panda's controls_allowed_lateral.
  enabled @1 :Bool;
  # openpilot should command lateral this frame. Equals selfdriveState.active whenever openpilot
  # itself is engaged; the two only differ in the lateralOnly state below.
  active @2 :Bool;
  # THE new state: steering is live while openpilot's own engagement is gone (the driver braked,
  # the PCM dropped cruise). Drives the "steering only" alert and the UI's engagement colour so
  # the car is never steering behind a UI that says "disengaged".
  lateralOnly @3 :Bool;
  # The MADS_DISENGAGE_LATERAL_ON_BRAKE policy bit as sent to the panda, i.e. the "Disengage on
  # brake" toggle as it was latched at car init. Reported so a log can be read without guessing.
  disengageOnBrake @4 :Bool;
}

# capnpfork2pnw: the fork's OWN onroad events, published by selfdrived as `onroadEventsPnw` in the
# same frame as (and just before) `onroadEvents`. Reuses the CustomReserved11 wire ID -- same slot,
# renamed, exactly as VtscState/MadsState did.
#
# WHY THEY ARE NOT IN log.capnp ANY MORE. They used to be enumerants @99-@104 of upstream's
# OnroadEvent.EventName, and upstream has since allocated every one of those ordinals itself
# (@99 lateralManeuver in 0.11.1; @100-@103 bigModel*/carNotReady in 0.11.2; @104
# userBookmarkNotPaired on master). A capnp ordinal is WIRE FORMAT, so that was a silent collision:
# on a newer upstream base our madsControlsMismatchLateral @102 decodes as bigModelFailed. Here they
# are in an enum only this fork allocates. docs/pnw/CAPNP-FORK-ORDINALS.md has the whole story and
# the migration for logs recorded with the old ordinals
# (selfdrive/test/process_replay/migration.py: migrate_pnwOnroadEvents).
struct OnroadEventsPnw @0xc2243c65e0340384 {
  events @0 :List(OnroadEventPnw);
}

struct OnroadEventPnw @0x84ddbb3c1051f1d9 {
  name @0 :EventName;

  # event types: the same fields, ordinals and meaning as log.capnp OnroadEvent
  enable @1 :Bool;
  noEntry @2 :Bool;
  warning @3 :Bool;
  userDisable @4 :Bool;
  softDisable @5 :Bool;
  immediateDisable @6 :Bool;
  preEnable @7 :Bool;
  permanent @8 :Bool;
  overrideLateral @10 :Bool;
  overrideLongitudinal @9 :Bool;

  # APPEND ONLY. An ordinal here is wire format exactly as it is upstream: never renumber, never
  # reuse -- retire a name by renaming it ...DEPRECATED. The order below is deliberately the order
  # the events had in log.capnp (@99..@104), so the relative sort order of the fork's events -- which
  # decides AlertManager ties -- is unchanged.
  enum EventName {
    greenLight @0;                   # was log.capnp EventName @99  (greenlight2pnw)
    leadDeparting @1;                # was @100 (greenlead2pnw)
    madsLateralOnly @2;              # was @101 (madsop2pnw)
    madsControlsMismatchLateral @3;  # was @102 (madsheartbeat2pnw) -- the MADS safety event
    cruiseOffRequested @4;           # was @103 (onebutton2pnw)
    madsResumeSetTooHigh @5;         # was @104 (engagegoal2pnw; nothing raises it since nosetcancel2pnw)
    sharpTurnHands @6;               # handsready2pnw: "Keep hands ready: sharp turn" (display only)
    wheelWeightLeft @7;              # wheelweight2pnw: "Wheel weight detected: left" (display only)
    wheelWeightRight @8;             # wheelweight2pnw: "Wheel weight detected: right" (display only)
    teslaFsdSelected @9;             # fsdguard2pnw: NO_ENTRY, stock Autosteer/FSD selected or its status missing
    teslaStockSteering @10;          # fsdguard2pnw: WARNING, the stock system started while the comma is engaged
    laneChangeRoadEdge @11;          # roadedge2pnw: WARNING, auto lane change held off by a road edge (display only)
  }
}

# capnpfork2pnw: per-panda fields that are the fork's own and have no upstream-reserved slot in
# log.capnp's PandaState. Published by pandad as `pandaStatesPnw` right after `pandaStates`, one
# entry per panda in the SAME ORDER. Reuses the CustomReserved12 wire ID.
#
# Only fields that fit NO upstream-reserved PandaState slot live here. PandaState keeps
# controlsAllowedLateral (@38) and healthPacketMismatch (@39), both Bools in the two Bool slots
# upstream reserved for forks, because selfdrived's lateral mismatch detector must read them from
# the SAME message as controlsAllowed.
struct PandaStatesPnw @0x9ccdc8676701b412 {
  pandas @0 :List(PandaStatePnw);
}

struct PandaStatePnw @0x897372de8fe0decd {
  # madsheartbeat2pnw: the DisengageReason that last took lateral authority down
  # (opendbc/safety/pnw/mads_declarations.h). Diagnostic only; 0 = none. Was PandaState @39 :UInt8
  # until capnpfork2pnw -- a TYPE collision with upstream's reserved `controlsAllowedRESERVED2 :Bool`.
  # Logs recorded before capnpfork2pnw still hold it (data byte 74 of PandaState); read those with
  # the writer's own schema, it is NOT migrated (see docs/pnw/CAPNP-FORK-ORDINALS.md).
  madsDisengageReason @0 :UInt8;
}

# radarvision2pnw: radard's DEBOUNCED vision-only state, published beside radarState every radard tick. visionOnly =
# radard ignores the radar tracks and follows the model's leads, because the radar reported a fault (reasons) and has
# not yet been healthy for RADAR_RECOVER_S. reasons = every RadarData.Error flag seen during this episode.
# Reuses the CustomReserved13 wire ID.
struct RadarStatePnw @0xcd96dafb67a082d0 {
  visionOnly @0 :Bool;
  reasons @1 :List(Text);
  # bigdrive3pnw: while the big model fills modelV2, radarState has its leads and these are the small model's, for the planner: a car that only the
  # small one sees brakes too. Else not present
  smallOne @2 :Lead;
  smallTwo @3 :Lead;

  struct Lead {                     # the names of RadarState.LeadData: log.capnp cannot be imported here
    dRel @0 :Float32;
    yRel @1 :Float32;
    vRel @2 :Float32;
    vLead @3 :Float32;
    vLeadK @4 :Float32;
    aLeadK @5 :Float32;
    aLeadTau @6 :Float32;
    modelProb @7 :Float32;
    present @8 :Bool;
    radar @9 :Bool;
    radarTrackId @10 :Int32 = -1;
  }
}

# pscmtakecontrol2pnw: car facts card publishes beside carState that upstream's CarState has no field for. Published
# by card on EVERY car, after carState (at most one 10 ms tick late).
# Reuses the CustomReserved14 wire ID.
struct CarStatePnw @0xb057204d7deadf3f {
  # Lane_Assist_Data3_FD1.LatCtlLim_D_Stat, the steering module's own lateral-limit report:
  # 0 LimitNotReached, 1 LimitClose, 2 LimitReached, 3 LimitWithDriverActive. Read only if pscmLatCtlLimSeen.
  pscmLatCtlLim @0 :UInt8;
  pscmLatCtlLimSeen @1 :Bool;   # false until the first Lane_Assist_Data3_FD1 frame of this card session, and when it was not decoded in this tick
  fordLeadDist @2 :Float32 = nan;   # autostart2pnw: m, Steer_Assist_Data (0x3D7), Ford's own lead object. NaN: no object or no message. For starts only
  fordObstacle @3 :Bool;   # autostart2pnw: 0x3D7 has a pedestrian, bicycle or unknown object at most 14 m in front. false: none or no message
  # port0113: the fork's fields of opendbc's car.capnp, moved here because upstream uses those ordinals itself
  teslaAutopilot @4 :TeslaAutopilot;         # fsdguard2pnw, was carState.teslaAutopilot @61
  speedClusterUnit @5 :SpeedUnit;            # truckdecode2pnw, was carState.cruiseState.speedClusterUnit @7
  speedLimitSign @6 :Float32;                # fordtsr2pnw, the number on the sign, not converted. 0 unless speedLimitSignStatus is valid
  speedLimitSignStatus @7 :SpeedLimitSignStatus;
  gapSetting @8 :UInt8;   # tesladial2pnw: 1 to 7, the distance dial of the Tesla's stalk. 0: no valid value, or another car (the Lightning's is in FordLatStatus)
  frontSonar @9 :Float32 = nan;   # usshold3pnw: m, the Tesla's front centre ultrasonic sensors (0x20E). inf: they see nothing. NaN: no message, or another car

  enum TeslaAutopilot {
    unavailable @0;    # this car does not decode it
    taccOnly @1;       # the only state openpilot may engage in
    selected @2;       # Autosteer/FSD is selected on the car's screen (0x218); stock is not steering
    stockSteering @3;  # the stock system is steering
    missing @4;        # 0x218 or 0x488 missing or stale, or a value of the setting that was never seen
  }
  enum SpeedUnit {
    unknown @0;
    mph @1;
    kph @2;
  }
  enum SpeedLimitSignStatus {
    unavailable @0;
    valid @1;
    noLimit @2;
    stale @3;
  }
}

# jetlink2pnw, shadow only: what the big model would have done with a frame, beside what the small model did. Every 4th answer (5 Hz),
# and at once when dropReason changes. The counts run since the link came up. Nothing on the comma reads it. The structs and services keep the reserved names, so log.capnp (upstream's file) is not touched.
struct CustomReserved15 @0xbd443b539493bc68 {
  frameId @0 :UInt32;             # modelV2.frameId of the same camera frame
  roundTripMs @1 :Float32;        # request sent to answer read, on the comma
  serverMs @2 :Float32;           # the part of it the computer says it needed
  dropReason @3 :Text;            # empty = a good answer; else why this frame has none, and the big* fields are 0
  missed @4 :UInt32;              # count: camera frames that never got here (link busy, modeld late, or modeld dropped them)
  modeldSkipped @5 :UInt32;       # count since modeld started: frames it did not copy because it was late
  history @6 :UInt32;             # frames the big model has seen since its history was reset; compare from about 100 on
  smallCurvature @7 :Float32;     # modelV2.action of the small model, which drives
  smallAcceleration @8 :Float32;
  bigCurvature @9 :Float32;
  bigAcceleration @10 :Float32;
  bigX @11 :List(Float32);        # the big model's path at ModelConstants.T_IDXS; the small one's is modelV2.position and velocity
  bigY @12 :List(Float32);
  bigV @13 :List(Float32);        # its speed plan
  late @14 :UInt32;               # count: answers after more than one camera frame (50 ms); a car could not have used them
  bad @15 :UInt32;                # count: answers that were not finite
  maxRoundTripMs @16 :Float32;    # the longest since the message before
  bigShouldStop @17 :Bool;        # jlswitch2pnw
  practice @18 :Text;             # jlswitch2pnw: the practice fault that this answer has, or that starts right after it (answers held back)
  timestampEof @19 :UInt64;       # jlswitch2pnw: of the same camera frame (customReserved16), modeld counts the answer's age from it
  bigConfidence @20 :Float32 = nan;  # jlball2pnw: the confidence ball's value from the big model's own meta, 0 to 1. NaN: not known
  bigAccelerationRaw @21 :Float32 = nan;  # jlswitch2pnw: bigAcceleration before the smoothing over 0.3 s, what bigShouldStop is made from. NaN: not known
  bigRate @22 :List(Float32);     # bigcurve3pnw: its orientationRate.z, with bigX. VTSC makes the curve from it, and bigX and bigY do not give it back beyond 8 s
}

# jetlink2pnw: modeld -> jetlink_shadowd, never logged (about 400 KB): the frame the small model just ran on
struct CustomReserved16 @0xfc6241ed8877b611 {
  frameId @0 :UInt32;
  frame @1 :Data;                 # the warped (2, 6, 128, 256) uint8 model input
  desire @2 :List(Float32);
  trafficConvention @3 :List(Float32);
  actionT @4 :List(Float32);
  vEgo @5 :Float32;
  skipped @6 :UInt32;
  smallCurvature @7 :Float32;
  smallAcceleration @8 :Float32;
  timestampEof @9 :UInt64;        # jlswitch2pnw: the camera's end of this frame, ns of the monotonic clock. modelV2's is the boot clock
  steeredCurvature @10 :Float32 = nan;  # jlswitch2pnw: controlsState.curvature while openpilot does not steer, from which modeld starts its curvature. Else NaN
}

# mapd2pnw: official pfeiferj mapd v2.0.6 cereal types, copied VERBATIM (same @IDs) from
# github.com/pfeiferj/mapd cereal/custom/custom.capnp so the prebuilt binary and openpilot
# agree on wire layout. MapdExtendedOut/MapdIn/MapdOut reuse the CustomReserved17/18/19 wire
# IDs (@0xa30662…/@0xc86a3d…/@0xa4f1eb…); the helper structs and enums are new named types.
struct MapdDownloadLocationDetails @0xff889853e7b0987f {
  location @0 :Text;
  totalFiles @1 :UInt32;
  downloadedFiles @2 :UInt32;
}

struct MapdDownloadProgress @0xfaa35dcac85073a2 {
  active @0 :Bool;
  cancelled @1 :Bool;
  totalFiles @2 :UInt32;
  downloadedFiles @3 :UInt32;
  locations @4 :List(Text);
  locationDetails @5 :List(MapdDownloadLocationDetails);
}

struct MapdPathPoint @0xd6f78acca1bc3939 {
  latitude @0 :Float64;
  longitude @1 :Float64;
  curvature @2 :Float32;
  targetVelocity @3 :Float32;
}

struct MapdExtendedOut @0xa30662f84033036c {
  downloadProgress @0 :MapdDownloadProgress;
  settings @1 :Text;
  path @2 :List(MapdPathPoint);
}

enum MapdInputType {
  download @0;
  setTargetLateralAccel @1;
  setSpeedLimitOffset @2;
  setSpeedLimitControl @3;
  setMapCurveSpeedControl @4;
  setVisionCurveSpeedControl @5;
  setLogLevel @6;
  setVisionCurveTargetLatA @7;
  setVisionCurveMinTargetV @8;
  reloadSettings @9;
  saveSettings @10;
  setEnableSpeed @11;
  setVisionCurveUseEnableSpeed @12;
  setMapCurveUseEnableSpeed @13;
  setSpeedLimitUseEnableSpeed @14;
  setHoldLastSeenSpeedLimit @15;
  setTargetSpeedJerk @16;
  setTargetSpeedAccel @17;
  setTargetSpeedTimeOffset @18;
  setDefaultLaneWidth @19;
  setMapCurveTargetLatA @20;
  loadDefaultSettings @21;
  loadRecommendedSettings @22;
  setSlowDownForNextSpeedLimit @23;
  setSpeedUpForNextSpeedLimit @24;
  setHoldSpeedLimitWhileChangingSetSpeed @25;
  loadPersistentSettings @26;
  cancelDownload @27;
  setLogJson @28;
  setLogSource @29;
  setExternalSpeedLimitControl @30;
  setExternalSpeedLimit @31;
  setSpeedLimitPriority @32;
  setSpeedLimitChangeRequiresAccept @33;
  acceptSpeedLimit @34;
  setPressGasToAcceptSpeedLimit @35;
  setAdjustSetSpeedToAcceptSpeedLimit @36;
  setAcceptSpeedLimitTimeout @37;
  setPressGasToOverrideSpeedLimit @38;
}

enum WaySelectionType {
  current @0;
  predicted @1;
  possible @2;
  extended @3;
  fail @4;
}

enum SpeedLimitOffsetType {
  static @0;
  percent @1;
}

struct MapdIn @0xc86a3d38d13eb3ef {
  type @0 :MapdInputType;
  float @1 :Float32;
  str @2 :Text;
  bool @3 :Bool;
}

enum RoadContext {
  freeway @0;
  city @1;
  unknown @2;
}

# mapd2pnw v2.2.0: HighwayClass copied VERBATIM (same ordinals) from mapd's
# cereal/custom/custom.capnp (PR #89). mapd's own comment: must be kept in
# perfect sync (names and values) with the HighwayClass enum in
# cereal/offline/offline.capnp — state.go casts directly between the two
# generated enum types. unknown means the way's highway tag was not one of
# the listed values, or the loaded map tiles predate this field.
enum HighwayClass {
  unknown @0;
  motorway @1;
  motorwayLink @2;
  trunk @3;
  trunkLink @4;
  primary @5;
  primaryLink @6;
  secondary @7;
  secondaryLink @8;
  tertiary @9;
  tertiaryLink @10;
  unclassified @11;
  residential @12;
  livingStreet @13;
}

struct MapdOut @0xa4f1eb3323f5f582 {
  wayName @0 :Text;
  wayRef @1 :Text;
  roadName @2 :Text;
  speedLimit @3 :Float32;
  nextSpeedLimit @4 :Float32;
  nextSpeedLimitDistance @5 :Float32;
  hazard @6 :Text;
  nextHazard @7 :Text;
  nextHazardDistance @8 :Float32;
  advisorySpeed @9 :Float32;
  nextAdvisorySpeed @10 :Float32;
  nextAdvisorySpeedDistance @11 :Float32;
  oneWay @12 :Bool;
  lanes @13 :UInt8;
  tileLoaded @14 :Bool;
  speedLimitSuggestedSpeed @15 :Float32;
  suggestedSpeed @16 :Float32;
  estimatedRoadWidth @17 :Float32;
  roadContext @18 :RoadContext;
  distanceFromWayCenter @19 :Float32;
  visionCurveSpeed @20 :Float32;
  mapCurveSpeed @21 :Float32;
  waySelectionType @22 :WaySelectionType;
  speedLimitAccepted @23 :Bool;
  # mapd2pnw v2.2.0: append-only, ordinals/types copied VERBATIM from mapd's
  # v2.2.0 custom.capnp (PRs #89/#90/#93/#94). Do not renumber @0-@23 above.
  highwayClass @24 :HighwayClass;
  wayId @25 :Int64;
  conditionalSpeedLimit @26 :Text;
}
