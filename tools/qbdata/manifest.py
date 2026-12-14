"""The list of config records (CONFIG-GEN.md 5.5): every value, where it comes from, and its Java name.

Standard library only. extract.py produces one record per entry; emit.py writes the Java names.

Fields of a record:
  key       JSON key, "group.name"
  kind      json | carried | derived | decision | ast | cad_call (CONFIG-GEN.md 5.3)
  unit      data unit (CAD units: mm, deg, g, s, count, ratio, rpm, ...); see UNITS in emit.py
  java      "Class.NAME" in QbConfig (the unit suffix is added by emit), or None for report-only records
  shape     None for a scalar, or a tuple of part labels for a short list (points: ("X", "Y", "Z"))
  frame     robot | robot@turret0 | turret | xz@turret0 | hood-local | None
  status    the default status for json, derived, and ast records (carried records carry their own)
  critical  True when the value is match-critical: a LAYOUT, CHANGING, CONFLICT, or verify value counts as a
            placeholder (QbConfig.Meta.PLACEHOLDER_COUNT, the approval gate C20)
  src       kind-specific source: json (file, path); derived (function, [input keys]); decision (id);
            ast (file, name, path); cad_call (call, field, fallback carried key)

M0 SNAPSHOT MODE (2026-12-14): the CAD modules under cad/assemblies are being edited by other runs, so extract reads
only the stable snapshots (cad/test/layout/**.json, cad/layout_plan.json, cad/LAYOUT-PLAN.md, and
review/design-review-2026-12/). Values the snapshots do not hold as numbers are `carried` with a witness, either in a
snapshot text or in the design's own record of the CAD (code/docs/design/CONFIG-GEN.md 5.5), and flagged verify.
When the CAD is stable again, the carried geometry turns back into `ast` records (handoff item in
docs/m0/handoffs-m0-config.md).
"""

CLASSES = ["Frame", "Size", "Mass", "Drive", "Odometry", "Imu", "Turret", "Shooter", "Hood", "ShotGeometry",
           "Limelight", "Webcam", "Lift", "Indexer", "Intake", "Shovel", "WallSensors", "Lights", "Directions",
           "Meta"]

# Classes whose points are in the TURRET frame (CONFIG-GEN.md 9.2). Records drawn at turret 0 (frame robot@turret0 or
# xz@turret0) are moved into the turret frame by emit (subtract the turret axis in x and y).
TURRET_CLASSES = {"Turret", "Shooter", "Hood", "ShotGeometry", "Limelight"}
# The few robot-frame points allowed in a turret class (the axis itself is where the turret frame starts).
ROBOT_FRAME_IN_TURRET_CLASS = {"turret.axis"}

CLASHES = "cad/test/layout/clashes.json"
REVIEW_PARTS = "review/design-review-2026-12/onshape/queen_bee_robot_stowed_parts.json"
WIRING_PARTS = "cad/test/layout/wiring/queen_bee_wiring_parts.json"

XYZ = ("X", "Y", "Z")
XY = ("X", "Y")
XZ = ("X", "Z")


def _r(key, kind, unit, java=None, shape=None, frame=None, status="LAYOUT", critical=False, src=None, note="",
       flags=(), reduce=None):
    return dict(key=key, kind=kind, unit=unit, java=java, shape=shape, frame=frame, status=status,
                critical=critical, src=src, note=note, flags=list(flags), reduce=reduce)


def J(key, unit, java, path, **kw):
    """A json record from a stable snapshot file. path: list of keys, indexes, or selectors
    {"field": f, "has": text} (the first list item whose f contains text) and {..., "all": True} (every such item; the
    rest of the path maps over them, and `reduce` ("max" or "min") makes one number)."""
    f = kw.pop("file", CLASHES)
    return _r(key, "json", unit, java, src=(f, path), **kw)


def C(key, unit, java=None, **kw):
    """A carried record: value, status, and witness live in data/carried.json."""
    return _r(key, "carried", unit, java, status=None, **kw)


def D(key, unit, java, fn, inputs, **kw):
    """A derived record: derive.FUNCS[fn](*input values)."""
    return _r(key, "derived", unit, java, src=(fn, list(inputs)), status=None, **kw)


def Dec(key, unit, java, decision_id, **kw):
    """A decision-only record (no CAD source): value from data/decisions.json, status FINAL."""
    return _r(key, "decision", unit, java, src=(decision_id,), status="FINAL", **kw)


R102 = {"field": "check", "has": "R102 start, 18 in cube (stowed)"}

RECORDS = [
    # ------------------------------------------------------------------------------------------------ size and mass
    J("size.startLo", "mm", None, ["size", R102, "lo"], shape=XYZ, frame="robot"),
    J("size.startHi", "mm", None, ["size", R102, "hi"], shape=XYZ, frame="robot"),
    D("size.startBox", "mm", "Size.START_BOX", "span", ["size.startLo", "size.startHi"], shape=("LENGTH", "WIDTH", "HEIGHT"),
      critical=True, note="R102 start box (stowed and at the -200 deg start stop): hi - lo"),
    J("size.startMargins", "mm", "Size.START_MARGIN", ["size", R102, "margins"], shape=XYZ),
    D("size.extentFront", "mm", "Size.EXTENT_FRONT", "extent_front", ["size.startLo", "size.startHi"], critical=True,
      note="From the pose point (footprint center) to the front face; Kinetic.setRobotExtents"),
    D("size.extentRear", "mm", "Size.EXTENT_REAR", "extent_rear", ["size.startLo", "size.startHi"], critical=True),
    D("size.extentLeft", "mm", "Size.EXTENT_LEFT", "extent_left", ["size.startLo", "size.startHi"], critical=True),
    D("size.extentRight", "mm", "Size.EXTENT_RIGHT", "extent_right", ["size.startLo", "size.startHi"], critical=True),
    J("size.playLength", "mm", "Size.PLAY_LENGTH", ["size", {"field": "check", "has": "R105 in play", "all": True},
      "length"], reduce="max", status="CHANGING",
      note="R105 in play, the longest pose; the CAD still has the v1 shovel blade (INSERT reach); the v2 shovel sets "
      "a new front reach [WAIT SHOVEL-SPEC-v2]"),
    J("size.playWidth", "mm", "Size.PLAY_WIDTH", ["size", {"field": "check", "has": "R105 in play", "all": True},
      "width"], reduce="max"),
    J("size.playHeight", "mm", "Size.PLAY_HEIGHT", ["size", {"field": "check", "has": "R105 in play", "all": True},
      "height"], reduce="max"),
    J("size.turretSweepRadius", "mm", "Size.TURRET_SWEEP_RADIUS",
      ["size", {"field": "check", "has": "R105 full turret sweep"}, "radius"], critical=True),
    J("size.turretSweepLength", "mm", "Size.TURRET_SWEEP_LENGTH",
      ["size", {"field": "check", "has": "R105 full turret sweep"}, "length"]),
    C("size.turretSweepLimit", "mm", "Size.TURRET_SWEEP_LIMIT"),
    C("size.ruleStartCube", "mm", "Size.RULE_START_CUBE"),
    C("size.ruleMaxLength", "mm", "Size.RULE_MAX_LENGTH"),
    C("size.ruleMaxWidth", "mm", "Size.RULE_MAX_WIDTH"),
    C("size.ruleMaxHeight", "mm", "Size.RULE_MAX_HEIGHT"),
    C("size.ruleClearance", "mm", "Size.RULE_CLEARANCE"),
    J("mass.total", "g", "Mass.TOTAL", ["mass", "stowed", "total_g"]),
    J("mass.cgStowed", "mm", "Mass.CG_STOWED", ["mass", "stowed", "cg_mm"], shape=XYZ, frame="robot"),
    J("mass.cgDeployed", "mm", "Mass.CG_DEPLOYED", ["mass", "deployed", "cg_mm"], shape=XYZ, frame="robot"),
    J("mass.module.turret", "g", None, ["mass", "stowed", "modules", "turret", "mass_g"]),
    J("mass.module.shooter", "g", None, ["mass", "stowed", "modules", "shooter", "mass_g"]),
    J("mass.module.lift", "g", None, ["mass", "stowed", "modules", "lift", "mass_g"]),
    J("mass.module.drive", "g", None, ["mass", "stowed", "modules", "drive", "mass_g"]),
    J("mass.module.flowerShovel", "g", None, ["mass", "stowed", "modules", "flower_shovel", "mass_g"],
      status="CHANGING", note="v1 shovel front end in the CAD; the v2 shovel replaces it [WAIT SHOVEL-SPEC-v2]"),
    Dec("mass.cap", "g", "Mass.CAP", "1"),
    C("mass.liftCarried", "g", "Mass.LIFT_CARRIED"),
    C("mass.yawInertia", "kg_m2", "Mass.YAW_INERTIA"),

    # ------------------------------------------------------------------------------------------------ drive
    C("drive.wheelDiameter", "mm", "Drive.WHEEL_DIAMETER", critical=True),
    C("drive.wheelWidth", "mm", "Drive.WHEEL_WIDTH"),
    C("drive.frontAxle", "mm", "Drive.FRONT_AXLE", shape=XYZ, frame="robot", critical=True),
    C("drive.rearAxleXz", "mm", "Drive.REAR_AXLE", shape=XZ, frame="robot", critical=True),
    D("drive.wheelFL", "mm", "Drive.WHEEL_FL", "wheel_fl", ["drive.frontAxle", "drive.rearAxleXz"], shape=XY,
      frame="robot", critical=True),
    D("drive.wheelBL", "mm", "Drive.WHEEL_BL", "wheel_bl", ["drive.frontAxle", "drive.rearAxleXz"], shape=XY,
      frame="robot", critical=True),
    D("drive.wheelFR", "mm", "Drive.WHEEL_FR", "wheel_fr", ["drive.frontAxle", "drive.rearAxleXz"], shape=XY,
      frame="robot", critical=True),
    D("drive.wheelBR", "mm", "Drive.WHEEL_BR", "wheel_br", ["drive.frontAxle", "drive.rearAxleXz"], shape=XY,
      frame="robot", critical=True),
    D("drive.trackWidth", "mm", "Drive.TRACK_WIDTH", "track_width", ["drive.frontAxle"], critical=True),
    D("drive.wheelbase", "mm", "Drive.WHEELBASE", "wheelbase", ["drive.frontAxle", "drive.rearAxleXz"], critical=True),
    D("drive.patternCenter", "mm", "Drive.PATTERN_CENTER", "pattern_center", ["drive.frontAxle", "drive.rearAxleXz"],
      shape=XY, frame="robot"),
    C("drive.beltTeethFront", "count", "Drive.BELT_TEETH_FRONT"),
    C("drive.beltTeethRear", "count", "Drive.BELT_TEETH_REAR"),
    C("drive.motorToWheel", "ratio", "Drive.MOTOR_TO_WHEEL_RATIO", critical=True),
    C("drive.motorRpm", "rpm", "Drive.MOTOR_FREE", critical=True),
    C("drive.motorPart", "text", "Drive.MOTOR_PART"),
    D("drive.freeSpeed", "m/s", "Drive.FREE_SPEED", "free_speed",
      ["drive.motorRpm", "drive.wheelDiameter", "drive.motorToWheel"]),
    Dec("drive.accelCapLiftDown", "accel_g", "Drive.ACCEL_CAP_LIFT_DOWN", "U-6", critical=True),
    Dec("drive.accelCapLiftUp", "accel_g", "Drive.ACCEL_CAP_LIFT_UP", "U-6", critical=True),
    C("drive.tipStowedForward", "accel_g", "Drive.TIP_STOWED_FORWARD"),
    C("drive.tipStowedRear", "accel_g", "Drive.TIP_STOWED_REAR"),
    C("drive.tipStowedSide", "accel_g", "Drive.TIP_STOWED_SIDE"),
    C("drive.tipDeployedForward", "accel_g", "Drive.TIP_DEPLOYED_FORWARD"),
    C("drive.tipDeployedRear", "accel_g", "Drive.TIP_DEPLOYED_REAR"),
    C("drive.tipDeployedSide", "accel_g", "Drive.TIP_DEPLOYED_SIDE"),

    # ------------------------------------------------------------------------------------------------ odometry, IMU
    J("odometry.podForwardCenter", "mm", "Odometry.POD_FORWARD_CENTER",
      ["printed/QB-DRIVE-21", "connectors", {"field": "name", "has": "center"}, "origin"], file=REVIEW_PARTS, shape=XYZ,
      frame="robot", status="CHANGING", critical=True,
      note="Forward pod enclosure block center (design review snapshot); R19 (b) may move the pods"),
    J("odometry.podStrafeCenter", "mm", "Odometry.POD_STRAFE_CENTER",
      ["printed/QB-DRIVE-22", "connectors", {"field": "name", "has": "center"}, "origin"], file=REVIEW_PARTS, shape=XYZ,
      frame="robot", status="CHANGING", critical=True,
      note="Strafe pod enclosure block center (design review snapshot); R19 (b) may move the pods"),
    D("odometry.xPodOffset", "mm", "Odometry.X_POD_OFFSET", "second", ["odometry.podForwardCenter"], critical=True,
      note="goBILDA: how far LEFT of the tracking point the forward (X) pod is; [MEASURE] by the spin test"),
    D("odometry.yPodOffset", "mm", "Odometry.Y_POD_OFFSET", "first", ["odometry.podStrafeCenter"], critical=True,
      note="goBILDA: how far FORWARD of the tracking point the strafe (Y) pod is; [MEASURE] by the spin test"),
    C("odometry.pinpointCenter", "mm", "Odometry.PINPOINT_CENTER", shape=XYZ, frame="robot"),
    C("odometry.podKind", "text", "Odometry.POD_KIND"),
    C("imu.hubFlip", "bool", "Imu.HUB_FLIP"),
    C("imu.logoFacing", "enum", "Imu.LOGO_FACING", critical=True),
    C("imu.usbFacing", "enum", "Imu.USB_FACING", critical=True),

    # ------------------------------------------------------------------------------------------------ turret
    C("turret.axis", "mm", "Turret.AXIS", shape=XY, frame="robot", critical=True),
    C("turret.housingZ", "mm", "Turret.HOUSING_Z"),
    C("turret.gearModule", "mm", "Turret.GEAR_MODULE"),
    C("turret.ringPitchRadius", "mm", "Turret.RING_PITCH_RADIUS"),
    C("turret.pinionPitchRadius", "mm", "Turret.PINION_PITCH_RADIUS"),
    C("turret.meshRadius", "mm", "Turret.MESH_RADIUS"),
    D("turret.ringTeeth", "count", "Turret.RING_TEETH", "teeth_from_pitch_radius",
      ["turret.ringPitchRadius", "turret.gearModule"]),
    D("turret.pinionTeeth", "count", "Turret.PINION_TEETH", "teeth_from_pitch_radius",
      ["turret.pinionPitchRadius", "turret.gearModule"]),
    D("turret.ratio", "ratio", "Turret.RATIO", "ratio", ["turret.ringTeeth", "turret.pinionTeeth"], critical=True),
    C("turret.pinionAngles", "deg", "Turret.PINION_ANGLE", shape=("A", "B")),
    C("turret.encoderGearAngle", "deg", "Turret.ENCODER_GEAR_ANGLE"),
    C("turret.hardStop", "deg", "Turret.HARD_STOP", critical=True),
    C("turret.softLimit", "deg", "Turret.SOFT_LIMIT", critical=True),
    Dec("turret.zeroStop", "deg", "Turret.ZERO_STOP", "16", critical=True),
    C("turret.idleTrackLimit", "deg", "Turret.IDLE_TRACK_LIMIT", critical=True),
    C("turret.encoderCountsPerRev", "count", "Turret.ENCODER_COUNTS_PER_REV", critical=True),
    D("turret.countsPerDeg", "count/deg", "Turret.", "counts_per_deg", ["turret.encoderCountsPerRev", "turret.ratio"],
      critical=True),
    C("turret.servoTopSpeed", "deg/s", "Turret.SERVO_TOP_SPEED"),
    C("turret.wrapSpareMin", "deg", "Turret.WRAP_SPARE_MIN"),
    D("turret.rotatingMass", "g", "Turret.ROTATING_MASS", "add", ["mass.module.turret", "mass.module.shooter"]),

    # ------------------------------------------------------------------------------------------------ shooter, hood
    C("shooter.motorPart", "text", "Shooter.MOTOR_PART"),
    C("shooter.motorRpm", "rpm", "Shooter.MOTOR_FREE"),
    C("shooter.motorCountsPerRev", "count", "Shooter.MOTOR_COUNTS_PER_REV", critical=True),
    C("shooter.motorPulleyTeeth", "count", "Shooter.MOTOR_PULLEY_TEETH"),
    C("shooter.mainPulleyTeeth", "count", "Shooter.MAIN_PULLEY_TEETH"),
    D("shooter.mainPerMotor", "ratio", "Shooter.MAIN_PER_MOTOR_RATIO", "ratio",
      ["shooter.motorPulleyTeeth", "shooter.mainPulleyTeeth"], critical=True),
    D("shooter.mainCountsPerRev", "count", "Shooter.MAIN_COUNTS_PER_REV", "counts_through",
      ["shooter.motorCountsPerRev", "shooter.mainPulleyTeeth", "shooter.motorPulleyTeeth"], critical=True),
    C("shooter.mainShaft", "mm", "Shooter.MAIN_SHAFT", shape=XZ, frame="xz@turret0", critical=True),
    C("shooter.mainWheelDiameter", "mm", "Shooter.MAIN_WHEEL_DIAMETER", critical=True),
    C("shooter.flywheelDiameter", "mm", "Shooter.FLYWHEEL_DIAMETER"),
    C("shooter.flywheelY", "mm", "Shooter.FLYWHEEL_Y"),
    C("shooter.rollerRest", "mm", "Shooter.ROLLER_REST", shape=XZ, frame="xz@turret0", critical=True),
    C("shooter.rollerDiameter", "mm", "Shooter.ROLLER_DIAMETER", critical=True),
    C("shooter.gearG1Teeth", "count", "Shooter.GEAR_G1_TEETH"),
    C("shooter.gearG2Teeth", "count", "Shooter.GEAR_G2_TEETH"),
    C("shooter.rollerPerMain", "ratio", "Shooter.ROLLER_PER_MAIN_RATIO", critical=True),
    C("shooter.surfaceRatio", "ratio", "Shooter.SURFACE_RATIO", critical=True),
    C("shooter.inertiaMain", "kg_m2", "Shooter.INERTIA_MAIN"),
    D("shooter.restGap", "mm", "Shooter.REST_GAP", "rest_gap",
      ["shooter.mainShaft", "shooter.rollerRest", "shooter.mainWheelDiameter", "shooter.rollerDiameter"]),
    C("shooter.floatMax", "mm", "Shooter.FLOAT_MAX"),
    C("shooter.floatDegAtMax", "deg", "Shooter.FLOAT_AT_MAX"),
    C("shooter.floatPollen", "mm", "Shooter.FLOAT_POLLEN", critical=True),
    C("shooter.floatNectar", "mm", "Shooter.FLOAT_NECTAR", critical=True),
    C("shooter.hoodK", "mm", "Shooter.HOOD_K", shape=("U", "V"), frame="hood-local"),
    C("shooter.hoodJ", "mm", "Shooter.HOOD_J", shape=("U", "V"), frame="hood-local"),
    C("shooter.hoodPhiStow", "deg", "Shooter.HOOD_PHI_STOW"),
    C("hood.stopHigh", "deg", "Hood.STOP_HIGH", critical=True),
    C("hood.stopLow", "deg", "Hood.STOP_LOW", critical=True),
    C("hood.softHigh", "deg", "Hood.SOFT_HIGH", critical=True),
    C("hood.softLow", "deg", "Hood.SOFT_LOW", critical=True),
    C("hood.sectorPitchRadius", "mm", "Hood.SECTOR_PITCH_RADIUS"),
    C("hood.pinionPitchDiameter", "mm", "Hood.PINION_PITCH_DIAMETER"),
    D("hood.ratio", "ratio", "Hood.RATIO", "hood_ratio", ["hood.sectorPitchRadius", "hood.pinionPitchDiameter"],
      critical=True),
    C("shot.releaseConceptZ", "mm", None, shape=("LOW", "HIGH"), note="WARN-level cross-check only (4.4)"),

    # ------------------------------------------------------------------------------------------------ cameras
    C("limelight.lensCarried", "mm", None, shape=XYZ, frame="robot@turret0"),
    _r("limelight.lens", "cad_call", "mm", "Limelight.LENS_CAD", shape=XYZ, frame="robot@turret0", status=None,
       critical=True,
       src=("shooter.ll_extrinsics", "lens_lift0", "limelight.lensCarried"),
       note="CAD lens at turret 0, lift 0 (lateral 95.0 mm). The code constant uses the user's fixed 100 mm "
       "(decision 8b): Limelight.LENS_Y_M; this CAD record is the golden-pose input and check C13's CAD side"),
    D("limelight.lensCode", "mm", "Limelight.LENS", "lens_with_lateral", ["limelight.lens", "limelight.bodyOffsetDecision"],
      shape=XYZ, frame="robot@turret0", critical=True,
      note="The lens with the user's fixed 100 mm lateral offset (decision 8b, README A7); the CAD lens lateral is "
      "95.0 mm (check C13 note)"),
    C("limelight.bodyCenter", "mm", "Limelight.BODY_CENTER", shape=XYZ, frame="robot@turret0"),
    C("limelight.lensLocal", "mm", "Limelight.LENS_LOCAL", shape=XYZ, frame=None),
    C("limelight.pitch", "deg", "Limelight.PITCH", critical=True),
    C("limelight.yawAtTurret0", "deg", "Limelight.YAW_AT_TURRET0", critical=True),
    C("limelight.roll", "deg", "Limelight.ROLL", critical=True),
    Dec("limelight.mount", "variant", "Limelight.MOUNT", "8b"),
    Dec("limelight.bodyOffsetDecision", "mm", "Limelight.BODY_OFFSET_DECISION", "8b"),
    C("webcam.center", "mm", "Webcam.CENTER", shape=XYZ, frame="robot"),
    C("webcam.yaw", "deg", "Webcam.YAW"),
    C("webcam.pitch", "deg", "Webcam.PITCH"),

    # ------------------------------------------------------------------------------------------------ lift
    C("lift.travel", "mm", "Lift.TRAVEL", critical=True),
    C("lift.deckZ", "mm", "Lift.DECK_Z", shape=("LOW", "HIGH")),
    C("lift.motorAxis", "mm", "Lift.MOTOR_AXIS", shape=XZ, frame="robot"),
    C("lift.motorPart", "text", "Lift.MOTOR_PART"),
    C("lift.mmPerPulleyTurn", "mm", "Lift.TRAVEL_PER_PULLEY_TURN", critical=True),
    C("lift.motorCountsPerRev", "count", "Lift.MOTOR_COUNTS_PER_REV", critical=True),
    D("lift.countsPerMm", "count/mm", "Lift.", "counts_per_mm", ["lift.motorCountsPerRev", "lift.mmPerPulleyTurn"],
      critical=True),
    C("lift.softLow", "mm", "Lift.SOFT_LOW", critical=True),
    C("lift.softHigh", "mm", "Lift.SOFT_HIGH", critical=True),
    C("lift.freeSpeed", "mm/s", "Lift.FREE_SPEED"),

    # ------------------------------------------------------------------------------------------------ indexer
    C("indexer.motorPart", "text", "Indexer.MOTOR_PART"),
    C("indexer.motorRpm", "rpm", "Indexer.MOTOR_FREE"),
    C("indexer.laneShaft", "mm", "Indexer.LANE_SHAFT", shape=XZ, frame="robot"),
    C("indexer.columnShaft", "mm", "Indexer.COLUMN_SHAFT", shape=XZ, frame="robot"),
    C("indexer.kickerZ", "mm", "Indexer.KICKER_Z"),
    C("indexer.columnTopZ", "mm", "Indexer.COLUMN_TOP_Z"),
    C("indexer.gateSpline", "mm", "Indexer.GATE_SPLINE", shape=XYZ, frame="robot"),
    C("indexer.gateCrankRadius", "mm", "Indexer.GATE_CRANK_RADIUS", critical=True),
    D("indexer.gateStroke", "mm", "Indexer.GATE_STROKE", "twice", ["indexer.gateCrankRadius"]),
    C("indexer.gateFingerZ", "mm", "Indexer.GATE_FINGER_Z", shape=("LOW", "HIGH")),
    C("indexer.ballSpeed", "m/s", "Indexer.BALL_SPEED"),
    C("indexer.s2BeamX", "mm", "Indexer.S2_BEAM_X"),
    C("indexer.s2BeamHalfSpan", "mm", "Indexer.S2_BEAM_HALF_SPAN"),
    C("indexer.s2BeamZ", "mm", "Indexer.S2_BEAM_Z"),
    C("indexer.cadencePollen", "s", "Indexer.CADENCE_POLLEN"),
    C("indexer.cadenceNectar", "s", "Indexer.CADENCE_NECTAR"),

    # ------------------------------------------------------------------------------------------------ intake
    C("intake.motorPart", "text", "Intake.MOTOR_PART"),
    C("intake.motorRpm", "rpm", "Intake.MOTOR_FREE"),
    C("intake.jackshaftTeeth", "count", "Intake.JACKSHAFT_TEETH"),
    C("intake.rollerTeeth", "count", "Intake.ROLLER_TEETH"),
    C("intake.rollerBeltTeeth", "count", "Intake.ROLLER_BELT_TEETH"),
    D("intake.rollerRatio", "ratio", "Intake.ROLLER_RATIO", "ratio", ["intake.rollerTeeth", "intake.jackshaftTeeth"],
      critical=True),
    C("intake.rollerDiameter", "mm", "Intake.ROLLER_DIAMETER"),
    D("intake.rollerRpm", "rpm", "Intake.ROLLER_FREE", "roller_rpm",
      ["intake.motorRpm", "intake.rollerTeeth", "intake.jackshaftTeeth"]),
    D("intake.rollerSurfaceSpeed", "m/s", "Intake.ROLLER_SURFACE_SPEED", "surface_speed",
      ["intake.rollerRpm", "intake.rollerDiameter"]),
    C("intake.s3Center", "mm", "Intake.S3_CENTER", shape=XYZ, frame="robot"),
    C("intake.s3LensX", "mm", "Intake.S3_LENS_X"),
    C("intake.vectorWheelZ", "mm", "Intake.VECTOR_WHEEL_Z", shape=("LOW", "HIGH")),
    C("intake.visorOpenZ", "mm", "Intake.VISOR_OPEN_Z", shape=("LOW", "HIGH")),
    C("intake.visorFlowerBottomZ", "mm", "Intake.VISOR_FLOWER_BOTTOM_Z"),
    C("intake.visorClosedZ", "mm", "Intake.VISOR_CLOSED_Z", shape=("LOW", "HIGH")),

    # ------------------------------------------------------------------------------------------------ shovel v2
    # FLOWER ONLY, never a floor scoop (the user, 2026-12-13). Every value below is a v1 placeholder
    # [WAIT SHOVEL-SPEC-v2]: proposal/h/shovel-v2/SHOVEL-SPEC-v2.md did not exist when this was written.
    Dec("shovel.flowerOnly", "bool", "Shovel.FLOWER_ONLY", "shovel-v2", critical=True,
        note="The shovel is used at a FLOWER only and is never a floor scoop (the user, 2026-12-13)"),
    C("shovel.insertUndersideZ", "mm", "Shovel.INSERT_UNDERSIDE_Z", critical=True),
    C("shovel.tipX", "mm", "Shovel.TIP_X", critical=True),
    C("shovel.tiltNominal", "deg", "Shovel.TILT_NOMINAL", critical=True),
    C("shovel.tiltMin", "deg", "Shovel.TILT_MIN", critical=True),
    C("shovel.tiltMax", "deg", "Shovel.TILT_MAX", critical=True),
    C("shovel.dockSlowSpeed", "m/s", "Shovel.DOCK_SLOW_SPEED", critical=True),
    C("shovel.dockSlowDistance", "mm", "Shovel.DOCK_SLOW_DISTANCE", critical=True),
    C("shovel.dockLateralTol", "mm", "Shovel.DOCK_LATERAL_TOL", critical=True),
    C("shovel.dockYawTol", "deg", "Shovel.DOCK_YAW_TOL", critical=True),
    C("shovel.secondsPerFlower", "s", "Shovel.SECONDS_PER_FLOWER", critical=True),

    # ------------------------------------------------------------------------------------------------ wall sensors
    C("wall.front.lens", "mm", "WallSensors.FRONT_LENS", shape=XYZ, frame="robot", critical=True),
    C("wall.left.lens", "mm", "WallSensors.LEFT_LENS", shape=XYZ, frame="robot", critical=True),
    C("wall.right.lens", "mm", "WallSensors.RIGHT_LENS", shape=XYZ, frame="robot", critical=True),
    C("wall.rear.lens", "mm", "WallSensors.REAR_LENS", shape=XYZ, frame="robot", critical=True),
    D("wall.front.direction", "unit", "WallSensors.FRONT_DIR", "wall_direction", ["wall.front.lens"], shape=XYZ,
      frame="robot", critical=True),
    D("wall.left.direction", "unit", "WallSensors.LEFT_DIR", "wall_direction", ["wall.left.lens"], shape=XYZ,
      frame="robot", critical=True),
    D("wall.right.direction", "unit", "WallSensors.RIGHT_DIR", "wall_direction", ["wall.right.lens"], shape=XYZ,
      frame="robot", critical=True),
    D("wall.rear.direction", "unit", "WallSensors.REAR_DIR", "wall_direction", ["wall.rear.lens"], shape=XYZ,
      frame="robot", critical=True),
    D("wall.front.inset", "mm", "WallSensors.FRONT_INSET", "wall_inset", ["size.extentFront", "wall.front.lens"]),
    D("wall.left.inset", "mm", "WallSensors.LEFT_INSET", "wall_inset", ["size.extentLeft", "wall.left.lens"]),
    D("wall.right.inset", "mm", "WallSensors.RIGHT_INSET", "wall_inset", ["size.extentRight", "wall.right.lens"]),
    D("wall.rear.inset", "mm", "WallSensors.REAR_INSET", "wall_inset", ["size.extentRear", "wall.rear.lens"]),
    C("wall.coneFull", "deg", "WallSensors.CONE_FULL"),
    C("wall.cleanRangeSides", "mm", "WallSensors.CLEAN_RANGE_FRONT_SIDES"),
    C("wall.cleanRangeRear", "mm", "WallSensors.CLEAN_RANGE_REAR"),
    C("wall.windowFrontRear", "mm", "WallSensors.WINDOW_FRONT_REAR"),
    C("wall.windowSides", "mm", "WallSensors.WINDOW_SIDES"),
    C("wall.analogFullScaleMm", "mm", "WallSensors.ANALOG_FULL_SCALE"),
    C("wall.analogFullScaleV", "V", "WallSensors.ANALOG_FULL_SCALE"),

    # ------------------------------------------------------------------------------------------------ lights
    C("lights.ledXy", "mm", "Lights.LED", shape=XY, frame="robot"),
    C("lights.colorPositions", "servo", "Lights.COLOR",
      shape=("OFF", "RED", "ORANGE", "YELLOW", "SAGE", "GREEN", "AZURE", "BLUE", "INDIGO", "VIOLET", "WHITE")),
]

BY_KEY = {r["key"]: r for r in RECORDS}

# Directions (CONFIG-GEN.md 6.4): measured once, in data/measured.json; until then the conventional defaults below,
# flagged verify. Key -> default.
DIRECTION_DEFAULTS = {
    "directions.frontLeft": "REVERSE", "directions.backLeft": "REVERSE",
    "directions.frontRight": "FORWARD", "directions.backRight": "FORWARD",
    "directions.flywheel": "FORWARD", "directions.lift": "FORWARD", "directions.intake": "FORWARD",
    "directions.indexer": "FORWARD",
    "directions.turretA": "FORWARD", "directions.turretB": "FORWARD", "directions.hood": "FORWARD",
    "directions.gate": "FORWARD", "directions.visor": "FORWARD", "directions.shovel": "FORWARD",
    "directions.turretEncoder": "FORWARD", "directions.liftEncoder": "FORWARD",
    "directions.podX": "FORWARD", "directions.podY": "FORWARD",
}


def keys():
    return [r["key"] for r in RECORDS]
