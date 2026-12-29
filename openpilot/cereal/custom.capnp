using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct ModularAssistiveDrivingSystem {
  state @0 :ModularAssistiveDrivingSystemState;
  enabled @1 :Bool;
  active @2 :Bool;
  available @3 :Bool;

  enum ModularAssistiveDrivingSystemState {
    disabled @0;
    paused @1;
    enabled @2;
    softDisabling @3;
    overriding @4;
  }
}

struct IntelligentCruiseButtonManagement {
  state @0 :IntelligentCruiseButtonManagementState;
  sendButton @1 :SendButtonState;
  vTarget @2 :Float32;

  enum IntelligentCruiseButtonManagementState {
    inactive @0;      # No button press or default state
    preActive @1;     # Pre-active state before transitioning to increasing or decreasing
    increasing @2;    # Increasing speed
    decreasing @3;    # Decreasing speed
    holding @4;       # Holding steady speed
  }

  enum SendButtonState {
    none @0;
    increase @1;
    decrease @2;
  }
}

# Same struct as Log.RadarState.LeadData
struct LeadData {
  dRel @0 :Float32;
  yRel @1 :Float32;
  vRel @2 :Float32;
  aRel @3 :Float32;
  vLead @4 :Float32;
  dPath @6 :Float32;
  vLat @7 :Float32;
  vLeadK @8 :Float32;
  aLeadK @9 :Float32;
  fcw @10 :Bool;
  status @11 :Bool;
  aLeadTau @12 :Float32;
  modelProb @13 :Float32;
  radar @14 :Bool;
  radarTrackId @15 :Int32 = -1;

  aLeadDEPRECATED @5 :Float32;
}

struct SelfdriveStateSP @0x81c2f05a394cf4af {
  mads @0 :ModularAssistiveDrivingSystem;
  intelligentCruiseButtonManagement @1 :IntelligentCruiseButtonManagement;
  buttonsPressed @2 :UInt16;
  buttonsReleaseToggle @3 :UInt16;

  enum AudibleAlert {
    none @0;

    engage @1;
    disengage @2;
    refuse @3;

    warningSoft @4;
    warningImmediate @5;

    prompt @6;
    promptRepeat @7;
    promptDistracted @8;

    # unused, these are reserved for upstream events so we don't collide
    reserved9 @9;
    reserved10 @10;
    reserved11 @11;
    reserved12 @12;
    reserved13 @13;
    reserved14 @14;
    reserved15 @15;
    reserved16 @16;
    reserved17 @17;
    reserved18 @18;
    reserved19 @19;
    reserved20 @20;
    reserved21 @21;
    reserved22 @22;
    reserved23 @23;
    reserved24 @24;
    reserved25 @25;
    reserved26 @26;
    reserved27 @27;
    reserved28 @28;
    reserved29 @29;
    reserved30 @30;

    promptSingleLow @31;
    promptSingleHigh @32;
  }
}

struct ModelManagerSP @0xaedffd8f31e7b55d {
  activeBundle @0 :ModelBundle;
  selectedBundle @1 :ModelBundle;
  availableBundles @2 :List(ModelBundle);

  struct DownloadUri {
    uri @0 :Text;
    sha256 @1 :Text;
  }

  enum DownloadStatus {
    notDownloading @0;
    downloading @1;
    downloaded @2;
    cached @3;
    failed @4;
    verifying @5;
  }

  struct DownloadProgress {
    status @0 :DownloadStatus;
    progress @1 :Float32;
    eta @2 :UInt32;
    speed @3 :Float32;
    canceling @4 :Bool;
    resuming @5 :Bool;
  }

  struct Chunk {
    fileName @0 :Text;
    sha256 @1 :Text;
  }

  struct Artifact {
    fileName @0 :Text;
    downloadUri @1 :DownloadUri;
    downloadProgress @2 :DownloadProgress;
    chunks @3 :List(Chunk);
  }

  struct Model {
    type @0 :Type;
    artifact @1 :Artifact;  # Main artifact
    metadata @2 :Artifact;  # Metadata artifact

    enum Type {
      supercombo @0;
      navigation @1;
      vision @2;
      policy @3;
      offPolicy @4;
      onPolicy @5;
      chunked @6;
    }
  }

  enum Runner {
    snpe @0;
    tinygrad @1;
    stock @2;
    jetlink @3;  # fork (G40): the big model runs on the phone or a computer on the link (sunnypilot/jetlink_adapter/pick.py)
  }

  struct Override {
    key @0 :Text;
    value @1 :Text;
  }

  struct ModelBundle {
    index @0 :UInt32;
    internalName @1 :Text;
    displayName @2 :Text;
    models @3 :List(Model);
    status @4 :DownloadStatus;
    generation @5 :UInt32;
    environment @6 :Text;
    runner @7 :Runner;
    is20hz @8 :Bool;
    ref @9 :Text;
    minimumSelectorVersion @10 :UInt32;
    overrides @11 :List(Override);
  }
}

struct LongitudinalPlanSP @0xf35cc4560bbf6ec2 {
  longitudinalPlanSource @1 :LongitudinalPlanSource;
  smartCruiseControl @2 :SmartCruiseControl;
  speedLimit @3 :SpeedLimit;
  vTarget @4 :Float32;
  aTarget @5 :Float32;
  events @6 :List(OnroadEventSP.Event);
  e2eAlerts @7 :E2eAlerts;
  # fork (2026-11-19): LOG-ONLY planner fields. Everything the offline reviews had to REBUILD from the plan
  # (longitudinalPlan.speeds/accels) and modelV2: the pre-cap candidate that lost/won the min(), the NoCloseCap factor
  # with its release-dwell state, the closing-speed estimate the cap used (3-state Kalman filter + 1 s raw-mean
  # envelope) with the filter's track-hygiene flags, and the e2e candidate's stages. APPENDED at ordinal 8: no existing
  # field is renamed, reordered or renumbered. Nothing here is read by control code.
  noClose @8 :NoClose;

  deprecated :group {
    dec @0 :DynamicExperimentalControlDEPRECATED;
  }

  struct DynamicExperimentalControlDEPRECATED {
    state @0 :DynamicExperimentalControlState;
    enabled @1 :Bool;
    active @2 :Bool;

    enum DynamicExperimentalControlState {
      acc @0;
      blended @1;
    }
  }

  struct SmartCruiseControl {
    vision @0 :Vision;
    map @1 :Map;

    struct Vision {
      state @0 :VisionState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      currentLateralAccel @3 :Float32;
      maxPredictedLateralAccel @4 :Float32;
      enabled @5 :Bool;
      active @6 :Bool;
    }

    struct Map {
      state @0 :MapState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      enabled @3 :Bool;
      active @4 :Bool;
    }

    enum VisionState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on vision range.
      entering @2; # A substantial turn is predicted ahead, adapting speed to turn comfort levels.
      turning @3; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      leaving @4; # Road ahead straightens. Start to allow positive acceleration.
      overriding @5; # System overriding with manual control.
    }

    enum MapState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on map range.
      turning @2; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      overriding @3; # System overriding with manual control.
    }
  }

  struct SpeedLimit {
    resolver @0 :Resolver;
    assist @1 :Assist;

    struct Resolver {
      speedLimit @0 :Float32;
      distToSpeedLimit @1 :Float32;
      source @2 :Source;
      speedLimitOffset @3 :Float32;
      speedLimitLast @4 :Float32;
      speedLimitFinal @5 :Float32;
      speedLimitFinalLast @6 :Float32;
      speedLimitValid @7 :Bool;
      speedLimitLastValid @8 :Bool;
    }

    struct Assist {
      state @0 :AssistState;
      enabled @1 :Bool;
      active @2 :Bool;
      vTarget @3 :Float32;
      aTarget @4 :Float32;
    }

    enum Source {
      none @0;
      car @1;
      map @2;
    }

    enum AssistState {
      disabled @0;
      inactive @1; # No speed limit set or not enabled by parameter.
      preActive @2;
      pending @3; # Awaiting new speed limit.
      adapting @4; # Reducing speed to match new speed limit.
      active @5; # Cruising at speed limit.
    }
  }

  enum LongitudinalPlanSource {
    cruise @0;
    sccVision @1;
    sccMap @2;
    speedLimitAssist @3;
  }

  struct E2eAlerts {
    greenLightAlert @0 :Bool;
    leadDepartAlert @1 :Bool;
  }

  # fork (2026-11-19): per-frame NoCloseOnLead (fork/no_close.py + fork/lead_closing.py) telemetry, 20 Hz, rlog + qlog.
  # Semantics are the deployed cap's own: `closingSpeed = max(filteredClosing, rawMeanClosing)`; `factor` is the min of
  # `rawFactor` over the last RELEASE_DWELL_S (so a tighten is immediate and a release needs the dwell); `tracked` is
  # "a lead is present or the filter is coasting a dropout"; `applies` is the cap's own gate for touching the ask.
  # `factor`/`rawFactor` DEFAULT TO 1: a message written before these fields existed (or a frame where the cap is not
  # running) therefore reads as "no cap", never as "fully capped" -- a reader must still gate on `enabled`/`applies`.
  struct NoClose {
    # which candidate won the min() over (MPC, cruise, e2e); mirrors log.LongitudinalPlan.LongitudinalPlanSource
    enum Candidate { cruise @0; lead0 @1; lead1 @2; lead2 @3; e2e @4; }

    enabled @0 :Bool;            # NoCloseOnLead param as read this frame
    leadPresent @1 :Bool;        # radarState.leadOne.present
    leadUsable @2 :Bool;         # the frame's vLead is finite and >= MIN_LEAD_SPEED_VALID
    tracked @3 :Bool;            # leadPresent or the closing filter is coasting a <= 0.5 s dropout
    applies @4 :Bool;            # tracked AND (leadUsable or coasting): the cap may touch the ask

    preCapAccel @5 :Float32;     # min(MPC, cruise, e2e) BEFORE the cap -- the ask the cap scales
    preCapSource @6 :Candidate;  # the candidate that set preCapAccel
    postCapAccel @7 :Float32;    # the NoClose cap's OUTPUT: preCapAccel after the cap (== preCapAccel when no cap / a
                                 # non-positive ask). NOT the published request: it is taken BEFORE every stage that runs
                                 # after the cap -- any optional later stage, the standstill-launch hold, the
                                 # ACCEL_MIN/MAX clip -- so on a frame where one of them changes the ask it differs from
                                 # the same frame's longitudinalPlan.aTarget, which is the final ask.

    factor @8 :Float32 = 1;      # dwelled cap factor actually applied, in [0, 1] (1 = no cap)
    rawFactor @9 :Float32 = 1;   # this frame's un-dwelled factor (before the min-window)
    dwellFrames @10 :UInt8;      # frames of the release-dwell window currently occupied (0 = window flushed)

    closingSpeed @11 :Float32;   # m/s, the estimate the cap used: max(filteredClosing, rawMeanClosing); 0 while the cap
                                 # is OFF or no lead is tracked (the three closing fields are reset, not the filter's state)
    filteredClosing @12 :Float32;  # m/s, the 3-state Kalman filter's gap rate (> 0 = the gap is shrinking); 0 while the
                                   # cap is OFF or no lead is tracked, even though the filter itself keeps running
    rawMeanClosing @13 :Float32;   # m/s, mean of (vEgo - vLead) over the last RAW_MEAN_S (~1 s), logged whether or not it
                                   # fed closingSpeed; 0 while the cap is OFF or no lead is tracked, or the envelope is empty
    vRelBias @14 :Float32;       # m/s, the filter's vRel bias state (vision vRel is biased for seconds at a time)
    filterValid @15 :Bool;       # the filter has a live track
    filterCoasting @16 :Bool;    # bridging a short lead dropout (<= HOLD_FRAMES)
    filterRejects @17 :UInt8;    # consecutive innovation-gate rejections (0..REINIT_FRAMES)
    gateReject @18 :Bool;        # this frame's dRel was rejected by the innovation gate
    reinit @19 :Bool;            # the track re-initialised this frame (REINIT_FRAMES rejections = a new lead)

    e2eGate @20 :Bool;           # far-lead e2e gate state this frame
    e2eGated @21 :Float32;       # e2e candidate after gate + turn limit (m/s^2)
    e2eFinal @22 :Float32;       # e2e candidate after AccelBoost + stop commitment -- what entered the min()
  }

  gasTrim @9 :GasTrim;   # RETIRED 2026-12-21: the planner gas trim (fork/gas_trim.py) is gone and nothing writes this struct any
                         # more. Kept because a capnp schema is append-only: logs from 2026-11-28 .. 2026-12-21 still decode, new logs
                         # carry the defaults (enabled / keyKnown False, askPreTrim / askPostTrim 0 = NOT the ask). DO NOT REUSE @9.

  struct GasTrim {   # RETIRED with gasTrim @9; the field notes below describe the logs that carry it
    # fork (lane-zeroask 2026-11-27): the gas-side integral trim's own state, so an offline review can separate the
    # planner's ask from what the trim added. WITHOUT askPreTrim the published ask already contains the trim and the
    # delivered/asked ratio reads near baseline by construction, which would make the whole trial look like a no-op.
    enabled @0 :Bool;          # GasTrim param as read this frame
    keyKnown @1 :Bool;         # the libparams knows the key (False = a stale build, feature forced OFF)
    abEnabled @2 :Bool;        # GasTrimAB: the arm alternates every AB_BLOCK_FRAMES
    armWanted @3 :UInt8;       # 1 = this block is a TRIM arm
    armEffective @4 :UInt8;    # 1 = the trim was actually applied on this frame
    askPreTrim @5 :Float32;    # the ask handed to the trim (after the cap and the standstill launch stage)
    askPostTrim @6 :Float32;   # the ask the trim published (== askPreTrim whenever it stood down)
    trimState @7 :Float32;     # the integrator state, clamped to [0, TRIM_MAX]
    trimApplied @8 :Float32;   # the ramped-in part actually added this frame
    capFactor @9 :Float32 = 1; # the no_close factor; < 1 freezes the trim (the cap owns the ask)
  }

  # fork (lane launch-style 2026-12-21; since 2026-12-29 keyed on LongitudinalPersonality alone, before that on the file
  # /data/launch_style_on): the launch floor's per-frame state (openpilot/sunnypilot/fork/launch_style.py). SENDER plannerd.
  # APPENDED at ordinal 10: nothing renumbered. `latched` is relayed by controlsd into carControlSP.launchStyle for the car
  # layer's launch pedal ceiling; everything else is log-only. While idle: latched False, state 0, floor 0, and the
  # candidate values (raw / pre-floor e2e / MPC / cruise) still filled from what the planner computed anyway.
  # NOTE: lane/l4-arrive-latched-2026-12-12 (unlanded) also appends @10 (arriveStop); whichever lands second renumbers.
  launchStyle @10 :LaunchStyle;

  struct LaunchStyle {
    enabled @0 :Bool;          # no error has latched the feature off (logs before 2026-12-29: and the switch file was there)
    state @1 :UInt8;           # 0 idle, 1 active (the schedule), 2 tail (the scheduled fade)
    latched @2 :Bool;          # state != idle: what controlsd relays to the car layer
    tau @3 :Float32;           # s since the arm (the standstill debounce's release frame)
    rawAccel @4 :Float32;      # modelV2.action.desiredAcceleration this frame (the RAW model ask every abort reads)
    rawPeak @5 :Float32;       # its peak since the arm
    e2ePreFloor @6 :Float32;   # the e2e candidate after gate / turn limit / AccelBoost (the floor's input)
    floor @7 :Float32;         # the floor this frame (0 when idle)
    e2eOut @8 :Float32;        # max(e2ePreFloor, floor): handed to the stop commitment and the min()
    mpcAccel @9 :Float32;      # the MPC candidate (not logged anywhere else when it is not the min)
    cruiseAccel @10 :Float32;  # the cruise candidate
    planV4 @11 :Float32;       # the model's planned speed at 4 s (intent; NaN when not evaluated)
    planVEnd @12 :Float32;     # ... at its horizon end
    exitReason @13 :UInt8;     # the last end / abort reason (codes: launch_style.EXIT_REASONS), held until the next arm
    arms @14 :UInt16;          # arms since plannerd start
    failed @15 :Bool;          # an exception latched the feature OFF for this drive
  }
}

struct OnroadEventSP @0xda96579883444c35 {
  events @0 :List(Event);

  struct Event {
    name @0 :EventName;

    # event types
    enable @1 :Bool;
    noEntry @2 :Bool;
    warning @3 :Bool;   # alerts presented only when  enabled or soft disabling
    userDisable @4 :Bool;
    softDisable @5 :Bool;
    immediateDisable @6 :Bool;
    preEnable @7 :Bool;
    permanent @8 :Bool; # alerts presented regardless of openpilot state
    overrideLateral @10 :Bool;
    overrideLongitudinal @9 :Bool;
  }

  enum EventName {
    lkasEnable @0;
    lkasDisable @1;
    manualSteeringRequired @2;
    manualLongitudinalRequired @3;
    silentLkasEnable @4;
    silentLkasDisable @5;
    silentBrakeHold @6;
    silentWrongGear @7;
    silentReverseGear @8;
    silentDoorOpen @9;
    silentSeatbeltNotLatched @10;
    silentParkBrake @11;
    controlsMismatchLateral @12;
    hyundaiRadarTracksConfirmed @13;
    experimentalModeSwitchedDEPRECATED @14;
    wrongCarModeAlertOnly @15;
    pedalPressedAlertOnly @16;
    laneTurnLeft @17;
    laneTurnRight @18;
    speedLimitPreActive @19;
    speedLimitActive @20;
    speedLimitChanged @21;
    speedLimitPending @22;
    e2eChime @23;
    laneChangeRoadEdge @24;
    bigModelReady @25;
    pedalFactoryCruiseLockout @26;  # fork: Hyundai gas interceptor, factory cruise MAIN armed (alert only)
    pedalBelowEngageSpeed @27;  # fork: Hyundai gas interceptor, SET/RES below minEnableSpeed refused (alert only)
    fca11BrakeLowSpeedDEPRECATED @28;  # fork (0040): RETIRED ordinal, was "FCA11: Take Over Below 12 km/h" (that floor is gone); kept so old logs decode, no alert defined
    driveModePersonalityLockout @29;  # fork: drive mode N/N-Custom blocks openpilot longitudinal (alert only)
    fca11Unavailable @30;  # fork (0030): FCA11-long is handed back to the camera for the rest of this ignition
    fca11SuperviseStop @31;  # fork (0040): steady YELLOW "supervise stop" while braking below 15 km/h (warning only)
    fca11StopComplete @32;  # fork (0040): steady YELLOW "stop complete - hold brake pedal" while holding at a stop (hand-off, NOT a cap)
    fca11BrakeNow @33;  # fork (0040): persistent RED "BRAKE NOW" - ESC non-response or hold lost; clears only on driver brake
    fca11CameraBraking @34;  # fork (0053): TRANSIENT - the stock camera is braking, openpilot braking paused (resumes on its own)
    fca11Divergence @35;  # fork (0053): panda refused FCA11 while the car layer saw no camera braking (Python <-> panda disagreement)
    driverMarkGoodDEPRECATED @36;  # RETIRED ordinal (FORK.md row 98), was "Marked GOOD"; kept so old logs decode, no alert defined
    driverMarkBadDEPRECATED @37;  # RETIRED ordinal (FORK.md row 98), was "Marked BAD"; kept so old logs decode, no alert defined
    fca11HoldNagSoft @38;  # fork (0043): hold countdown 1/4 - SILENT banner at 60 s ("Stopped - press the brake")
    fca11HoldNagLoud @39;  # fork (0043): hold countdown 2/4 - audible and CONTINUOUS from 90 s (soundd loops warningSoft)
    fca11HoldExpired @40;  # fork (0043): hold countdown 4/4 - 120 s: the brakes ARE released (PERMANENT + NO_ENTRY until brake)
    fca11HoldNagFinal @41;  # fork (0043): hold countdown 3/4 - warningImmediate at 110 s ("brakes release in 10 s")
    fca11LongDropped @42;  # fork (L5): the FCA11 braking-unavailable latch (or the lever leaving D) dropped an ENGAGED longitudinal - long-only takeover
    fca11EngageRefused @43;  # fork (L5): an engage request refused while FCA11 braking is unavailable or the lever is in S / M (the reason + what to do)
    fca11UnavailableReminder @44;  # fork (L5): the braking-unavailable banner re-announced when the car leaves Park
    curveSpeedTooFastDEPRECATED @45;  # RETIRED ordinal (FORK.md row 198), was "Too Fast for the Curve Ahead"; kept so old logs decode, no alert defined
  }
}

struct CarParamsSP @0x80ae746ee2596b11 {
  flags @0 :UInt32;        # flags for car specific quirks in sunnypilot
  safetyParam @1 : Int16;  # flags for sunnypilot's custom safety flags
  pcmCruiseSpeed @3 :Bool;
  intelligentCruiseButtonManagementAvailable @4 :Bool;
  enableGasInterceptor @5 :Bool;
  fca11Brake @6 :Bool;  # fork: production FCA11 longitudinal braking toggle (HyundaiFca11Brake), default OFF
  fca11AffineGain @7 :Bool;  # RETIRED 2026-12-29 (patch 0090, FORK.md row 216): picked between the FCA11 brake laws; one law is left (no reader, no
                             # writer, no field in the opendbc CarParamsSP dataclass). Kept: append-only schema, new logs carry False, old logs of
                             # this car carry True. DO NOT REUSE @7 or the name.
  fca11Shadow @8 :Bool;  # RETIRED 2026-12-21 (patch 0077): the FCA11 SHADOW log-only mode is gone (no param, no reader, no writer, no field in
                         # the opendbc CarParamsSP dataclass). The slot stays because a capnp schema is append-only: old logs still decode,
                         # new logs carry False. DO NOT REUSE @8 or the name.
  fca11DynamicBrakes @10 :Bool;  # RETIRED 2026-12-29 (patch 0090, FORK.md row 216), with @7 and for the same reason. DO NOT REUSE @10 or the name.
  fca11StopHoldClutch @11 :Bool;  # RETIRED 2026-11-10 (patch 0044): the stop-hold PAIR lane is gone from the host (no param, no
                                  # reader, no writer, no field in the opendbc CarParamsSP dataclass). The slot is kept because a capnp
                                  # schema is append-only - old logs still decode, new logs carry False. DO NOT REUSE @11 or the name.
                                  # FORK.md row 143 says why the lane cannot work on this car.
  pedalDeliveryLaw @9 :Bool;  # fork (17c): measured-inverse pedal law for negative asks + pedal-path ask filter (HyundaiPedalDeliveryLaw, default OFF); mirrors opendbc CarParamsSP
  gasRiseLag @12 :Bool;  # fork (0042-Z): rise-only first-order lag on the accel ask ahead of the pedal law (HyundaiGasRiseLag, default OFF); mirrors opendbc CarParamsSP
  fca11PedalGuard @13 :UInt8;  # PROPOSAL (0045): pedal-fault guard mode (param HyundaiFca11PedalGuard, INT, default 0 = deployed). Bitfield 1 = grace window after hyundai_init, 2 = N consecutive fault frames; mirrors opendbc CarParamsSP and the panda safetyParam bits 4096/8192
  fca11StandstillClamp @14 :Bool;  # fork (0056, TEST SETTING): FCA11 standstill clamp - the stopped hold reaches its 30 steps at the panda's +4 per sent frame (param HyundaiFca11StandstillClamp, default OFF); mirrors opendbc CarParamsSP. Also the A/B arm marker in every rlog
  pedalHoldFit @15 :Bool;  # fork (0047): the pedal law's MEASURED low/mid-speed hold table (param HyundaiPedalHoldFit, default OFF); identical to the deployed hold at 0 m/s and at 20 m/s and up; mirrors opendbc CarParamsSP
  fca11StrongHold @16 :UInt8;  # fork (0057, TEST SETTING): "Stronger Hold At Stops" - 0 off / 1 on (a held stop may rise from 30 to 40 steps at a real standstill) / 2 the parked staircase test 32-46 (param HyundaiFca11StrongHold, INT, default 0); mirrors opendbc CarParamsSP. Also the arm marker in every rlog
  cruiseDeliveryMap @17 :Bool;  # RETIRED 2026-12-29 (patch 0086, FORK.md row 197): the 0063 cruise delivery map is gone (no reader, no writer, no field
                                # in the opendbc CarParamsSP dataclass). Kept: append-only schema, new logs carry False. DO NOT REUSE @17 or the name.

  neuralNetworkLateralControl @2 :NeuralNetworkLateralControl;

  struct NeuralNetworkLateralControl {
    model @0 :Model;
    fuzzyFingerprint @1 :Bool;

    struct Model {
      path @0 :Text;
      name @1 :Text;
    }
  }
}

struct CarControlSP @0xa5cd762cd951a455 {
  mads @0 :ModularAssistiveDrivingSystem;
  params @1 :List(Param);
  leadOne @2 :LeadData;
  leadTwo @3 :LeadData;
  intelligentCruiseButtonManagement @4 :IntelligentCruiseButtonManagement;
  # fork: raw LongitudinalPersonality (0 = aggressive, 1 = standard, 2 = relaxed; cereal
  # log.LongitudinalPersonality) so car-brand controllers can scale driver-felt actuation by the feel dial (Hyundai
  # pedal law: launch ceiling / pull gain / interceptor cap). 0 in capnp is aggressive, so the opendbc mirror defaults
  # to standard and the producer always writes it; consumers clamp anything unknown to standard.
  personality @5 :UInt8;
  # fork (adurham): raw CLU13 drive mode (1 normal / 2 eco / 3 sport / 6 N-custom / 7 N; 0 = unknown), mirrored from
  # CarStateSP.driveMode. The Hyundai pedal DELIVERY law is only valid in the mode it was measured in (NORMAL), so the
  # car layer gates the measured inverse on this value instead of applying it blindly in ECO/SPORT.
  driveMode @6 :UInt8;
  # fork (lane launch-style 2026-12-21): the planner's launch latch (longitudinalPlanSP.launchStyle.latched), relayed by
  # controlsd only while that message is alive and valid (else False). RECEIVER: the Hyundai pedal law's launch ceiling
  # (opendbc .../hyundai/launch_style.py, with its own hard timeout).
  # NOTE: lane/l4-arrive-latched-2026-12-12 (unlanded) also appends @7 (stopIntent); whichever lands second renumbers.
  launchStyle @7 :Bool;

  struct Param {
    key @0 :Text;
    type @2 :ParamType;
    value @3 :Data;

    valueDEPRECATED @1 :Text; # The data type change may cause issues with backwards compatibility.
  }

  enum ParamType {
    string @0;
    bool @1;
    int @2;
    float @3;
    time @4;
    json @5;
    bytes @6;
  }
}

struct BackupManagerSP @0xf98d843bfd7004a3 {
  backupStatus @0 :Status;
  restoreStatus @1 :Status;
  backupProgress @2 :Float32;
  restoreProgress @3 :Float32;
  lastError @4 :Text;
  currentBackup @5 :BackupInfo;
  backupHistory @6 :List(BackupInfo);

  enum Status {
    idle @0;
    inProgress @1;
    completed @2;
    failed @3;
  }

  struct Version {
    major @0 :UInt16;
    minor @1 :UInt16;
    patch @2 :UInt16;
    build @3 :UInt16;
    branch @4 :Text;
  }

  struct MetadataEntry {
    key @0 :Text;
    value @1 :Text;
    tags @2 :List(Text);
  }

  struct BackupInfo {
    deviceId @0 :Text;
    version @1 :UInt32;
    config @2 :Text;
    isEncrypted @3 :Bool;
    createdAt @4 :Text;  # ISO timestamp
    updatedAt @5 :Text;  # ISO timestamp
    sunnypilotVersion @6 :Version;
    backupMetadata @7 :List(MetadataEntry);
  }
}

struct CarStateSP @0xb86e6369214c01c8 {
  speedLimit @0 :Float32;
  driveMode @1 :UInt8;  # fork: raw CLU13 CF_Clu_DriveMode (1 normal/2 eco/3 sport/6 N custom/7 N), 0 unknown
  fca11Unavailable @2 :Bool;  # fork (0030): FCA11-long braking is unavailable for the rest of this ignition. The panda's
                              # cut clears ONLY on hyundai_init; it can be latched by a SINGLE pedal SCE frame at the instant
                              # the Hyundai safety is applied (1a0 2026-11-09: 7.191973 s, 14 ms before the car-layer mirror,
                              # then 187/187 actuating frames refused for the whole drive). fca11CutSource says WHICH latch.
  # fork (0040): the three FCA11 braking alerts (see onroad EventNameSP fca11SuperviseStop/StopComplete/BrakeNow).
  superviseStop @3 :Bool;  # steady YELLOW: braking below 15 km/h ("supervise stop")
  stopComplete @4 :Bool;  # steady YELLOW: at/near a stop while holding ("stop complete - hold brake pedal")
  brakeNow @5 :Bool;  # persistent RED: ESC non-response or hold lost ("BRAKE NOW"); clears only on driver brake
  fuelLevel @6 :Float32;  # fork (0047): CLU13 CF_Clu_FuelLevel - tank % (KDMLink-validated sender decode;
                           # see opendbc/sunnypilot/car/hyundai/fuel_level.py); 0 = no valid level accepted yet
  # fork (0048): KDMLink-derived telemetry (see opendbc/sunnypilot/car/hyundai/carstate_ext.py
  # update_telemetry); 0 = not decoded / no frame yet unless stated.
  intakeTemp @7 :Float32;       # EMS_453 degC (x0.75 - 48)
  lateralAccel @8 :Float32;    # ESP_49D g (16-bit centered; 0 is a real value)
  longAccel @9 :Float32;       # ESP_49D g (12-bit)
  batteryVoltage @10 :Float32; # BATT_568 V (x0.1)
  # N_MODE_4A0 N-Custom settings: 0/1/2 per setting, 3 = unset/default (all 0 while NORMAL)
  nModeEngine @11 :UInt8;       # 0 Normal / 1 Sport / 2 Sport+
  nModeSuspension @12 :UInt8;   # 0 Comfort / 1 Normal / 2 Sport
  nModeEsc @13 :UInt8;          # 0 On / 1 Sport / 2 Off
  nModeExhaust @14 :UInt8;      # 0 Quiet / 1 Normal / 2 Sport+
  nModeRevMatch @15 :UInt8;     # 0 off / 1 on
  nModeELSD @16 :UInt8;         # 0 Normal / 1 Sport / 2 Sport+
  nModeSteering @17 :UInt8;     # 0 Comfort / 1 Normal / 2 Sport
  fca11CameraBraking @18 :Bool;  # fork (0053): TRANSIENT - stock camera braking, openpilot braking paused (self-releasing)
  fca11Divergence @19 :Bool;     # fork (0053): panda refused FCA11 while the car layer saw no camera braking
  driverMark @20 :UInt8;         # RETIRED 2026-12-29 (patch 0088, FORK.md rows 98 / 115): the driver marks are gone, nothing writes this.
                                 # Kept: a capnp schema is append-only (old logs still decode, new logs carry 0). DO NOT REUSE @20 or the name.
  holdNag @21 :UInt8;            # fork (0043): standstill hold countdown MEASURED FROM THE DEAD STOP (all four wheels at
                                 # rest, not just FL/RR), 0 none / 1 soft (60 s) / 2 loud (90 s) / 3 final (110 s) /
                                 # 4 EXPIRED (120 s, a STICKY latch). Raised as EventNameSP.fca11HoldNagSoft /
                                 # fca11HoldNagLoud / fca11HoldNagFinal / fca11HoldExpired. At 4 LONGITUDINAL control
                                 # disengages and the brakes ARE released; lateral (MADS) stays engaged by design
                                 # (mads.py l.205 strips pcmDisable before the MADS state machine). The latch survives
                                 # the counter reset and clears on the driver's brake press OR once the car is DRIVEN
                                 # AWAY (vEgo > FCA11_HOLD_NAG_CLEAR_V_MS = 3.0 m/s, CD5 - so a driver who pulls away
                                 # on the gas is not left under a permanent red alert); the counter itself is a pure
                                 # observer of the SENT level
  fca11CutSource @22 :UInt8;     # fork (0044): WHY fca11Unavailable is up, so a qlog alone answers it - bitfield
                                 # 1 = pedal-fault latch, 2 = echo-confirmed refusal wall, 4 = divergence latch (0083);
                                 # 0 = not unavailable. Written at the SAME site as fca11Unavailable; observability
                                 # only, it changes no byte on the wire.
  fca11LatchReason @23 :UInt8;   # fork (L5 C): WHICH branch raised fca11Unavailable (fca11_long FCA11_LATCH_REASON_*):
                                 # 1 pedal STATE fault (deployed any-frame rule), 2 pedal fault through a 0045 guard,
                                 # 3 echo-confirmed refusal wall, 4 0053 probation, 5 restored in a restarted card,
                                 # 6 divergence latch (0083); on the clear 0x20 (camera hand-back) / 0x40 (healed:
                                 # accepted actuating echo) / 0x80 (requalified: the L5 panda re-arm ACK) is OR-ed in.
                                 # Written at the edges only and kept in between; 0 = never latched. Observability only.
  fca11LatchDetail @24 :UInt16;  # fork (L5 C): the frame data behind it: pedal = STATE nibble << 8 | fault frames (or
                                 # the trailing run with a guard); refusal wall / probation = refused echoes; restored
                                 # = the stored cut source; divergence = its events. Observability only.
  fca11DriverThrottle @25 :Bool; # RETIRED 2026-12-29 (patch 0085, FORK.md row 202): brake under the driver's light throttle is gone, nothing
                                 # writes this. Kept: a capnp schema is append-only (old logs decode, new logs carry False). DO NOT REUSE @25.
}

struct LiveMapDataSP @0xf416ec09499d9d19 {
  speedLimitValid @0 :Bool;
  speedLimit @1 :Float32;
  speedLimitAheadValid @2 :Bool;
  speedLimitAhead @3 :Float32;
  speedLimitAheadDistance @4 :Float32;
  roadName @5 :Text;
  roadType @6 :RoadType;

  enum RoadType {
    unknown @0;
    interstate @1;
    highway @2;
    urban @3;
  }
}

struct ModelDataV2SP @0xa1680744031fdb2d {
  laneTurnDirection @0 :TurnDirection;
  leftLaneChangeEdgeBlock @1 :Bool;
  rightLaneChangeEdgeBlock @2 :Bool;
  blendfulCurvature @3 :Float32;
  blendfulTrust @4 :Float32;
  modelCurvature @5 :Float32;
  blendfulGoingAround @6 :Bool;
  blendfulLeftProb @7 :Float32;
  blendfulRightProb @8 :Float32;
  blendfulLaneWidth @9 :Float32;

  enum TurnDirection {
    none @0;
    turnLeft @1;
    turnRight @2;
  }
}

struct GpsLocationSP @0xcb9fd56c7057593a {
  latitude @0 :Float64;
  longitude @1 :Float64;
  speed @2 :Float32;
  bearingDeg @3 :Float32;
  horizontalAccuracy @4 :Float32;  # m
  bearingAccuracyDeg @5 :Float32;
  hasFix @6 :Bool;
  gpsOK @7 :Bool;  # a raw fix arrived in the last 2 s
  fused @8 :Bool;  # false while passing the raw fix through
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}
