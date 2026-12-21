"""Configuration names and hub ports for the CAD's cables (CONFIG-GEN.md 5.6). Standard library only.

The configuration NAME of each device is a code decision, so it lives here, keyed by the CAD cable id (W-xxx, the
heat-shrink label). extract.py joins these rows with the cables in the CAD's wiring snapshot (check C5) and writes the
joined rows into data/queen-bee.json; emit.py writes Ports.java, robot-config/QueenBee.xml, and docs/HARDWARE.md from
them.

M0 SNAPSHOT MODE: the stable wiring snapshot (cad/test/layout/wiring/queen_bee_wiring_parts.json) lists every cable
id and its run, but not the hub-port end text ("CH M0") that cad/assemblies/wiring.py CABLES holds. Until that file
is stable, each row carries its hub port (`hub_port`, from CONFIG-GEN.md 5.6 and the 2026-12-09 port plan), flagged
verify, and the join checks the cable ids both ways.

Each row: cable id, config name, Java constant, XML element (None: not in the XML body), Java type, module and
disconnect (rules 15 and 21), part, job, note, and hub port. `role` marks a second use of a config entry (an encoder
read through a motor's entry). `internal` rows have no CAD cable (the Control Hub's own IMU). `retired` rows are
cables the code no longer uses (a WARN while the CAD still wires them). `power_only` rows use a port but have no
configuration entry.
"""

import re

# Hub port text in the CAD: "CH M0", "EH S1", "CH A3", "CH I2C2", "CH D3", "CH D4-5", "CH E0", "CH USB3".
HUB_PORT = re.compile(r"^(CH|EH) (M|E|S|A|D|I2C|USB)(\d+)(?:-(\d+))?$")
KIND_OF = {"M": "MOTOR", "E": "ENCODER", "S": "SERVO", "A": "ANALOG", "D": "DIGITAL", "I2C": "I2C", "USB": "USB"}

# Per-hub limits (CONFIG-GEN.md 5.6, check C5).
HUB_LIMITS = {"MOTOR": 4, "ENCODER": 4, "SERVO": 6, "ANALOG": 4, "DIGITAL": 8, "I2C": 4, "USB": 3}
SPM_CHANNELS = 6

# XML element for each port kind (an element must fit its port kind).
XML_FOR_KIND = {
    "MOTOR": {"goBILDA5202SeriesMotor"},
    "SERVO": {"Servo", "ContinuousRotationServo"},
    "ANALOG": {"AnalogInput"},
    "DIGITAL": {"DigitalDevice"},
    "I2C": {"RevColorSensorV3", "REV_VL53L0X_RANGE_SENSOR", "goBILDAPinpoint", "ControlHubImuBHI260AP"},
    "ENCODER": {None},
    "USB": {None},
}

# Rule 20: hard stops only. A device kind or name that is a mechanism switch is refused.
SWITCH_WORDS = ("limit", "zero", "switch", "s4")

# Modules fixed to the chassis: their leads plug straight into a hub and name no disconnect (rules 15 and 21).
CHASSIS_MODULES = ("ELECTRONICS", "SENSING")

MOTOR = "goBILDA5202SeriesMotor"
SERVO = "Servo"
CR_SERVO = "ContinuousRotationServo"
ANALOG = "AnalogInput"
DIGITAL = "DigitalDevice"


# Hub port per cable (CONFIG-GEN.md 5.6; the 2026-12-09 port plan). Carried until wiring.py is a stable input.
HUB_PORTS = {
    "W-DRV-FL": "CH M0", "W-DRV-BL": "CH M1", "W-DRV-FR": "CH M2", "W-DRV-BR": "CH M3", "W-TUR-ENC": "CH E0",
    "W-FLY-PWR": "EH M0", "W-FLY-ENC": "EH E0", "W-LIFT-PWR": "EH M1", "W-LIFT-ENC": "EH E1",
    "W-INT-PWR": "EH M2", "W-INT-ENC": "EH E2", "W-IDX-PWR": "EH M3", "W-IDX-ENC": "EH E3",
    "W-SPM-IN1": "CH S0", "W-SPM-IN2": "CH S1", "W-SPM-IN3": "CH S2", "W-GATE-SRV": "CH S3", "W-SPM-IN4": "CH S4",
    "W-LED": "CH S5", "W-SPM-IN5": "EH S0",
    "W-S3": "CH A0", "W-HOOD-FB": "CH A2", "W-WALL-L": "CH A3",
    "W-SWING-FB": "EH A0", "W-WALL-R": "EH A1", "W-WALL-B": "EH A3",
    "W-S2-RX": "CH D3", "W-S2-TX": "CH D4-5",
    "W-S1": "CH I2C1", "W-WALL-F": "CH I2C2", "W-PINPOINT": "CH I2C3",
    "W-LL-USB": "CH USB3", "W-CAM-USB": "CH USB2",
}

# CAD cables that do not end on a hub device port, with the reason (check C5 accepts them without a device row).
NOT_HUB_LEADS = {
    "W-BAT": "battery to the switch (power)", "W-SW": "main switch (power)", "W-FUSE": "fused light-bar feed (power)",
    "W-PWR-CH": "Control Hub power", "W-PWR-EH": "Expansion Hub power", "W-PWR-SPM": "Servo Power Module power",
    "W-RS485": "hub-to-hub RS-485 link",
    "W-MOT-FL": "drive motor lead, motor to its module disconnect", "W-MOT-BL": "drive motor lead, motor to its module disconnect",
    "W-MOT-FR": "drive motor lead, motor to its module disconnect", "W-MOT-BR": "drive motor lead, motor to its module disconnect",
    "W-POD-X": "odometry pod to the Pinpoint", "W-POD-Y": "odometry pod to the Pinpoint",
    "W-TUR-A": "SPM output 1 to turret servo A", "W-TUR-B": "SPM output 2 to turret servo B",
    "W-HOOD-SRV": "SPM output 3 to the hood servo", "W-ESC-SRV": "SPM output 4 to the escapement servo (indexer joint J-IDX-ESC)",
    "W-SWING-SRV": "SPM output 5 to the shovel servo (CAD name: FLOWER swing)",
}

# Rows whose port and actuator wait for the v2 shovel spec.
WAIT_SHOVEL = "[WAIT SHOVEL-SPEC-v2]"


def _d(cable, name, const, xml, java, module, disconnect, part, job, note="", **extra):
    row = dict(cable=cable, name=name, const=const, xml=xml, java=java, module=module, disconnect=disconnect,
               part=part, job=job, note=note, role="", internal=False, retired=False, power_only=False,
               renamed_from="", spm=None, hub_port=HUB_PORTS.get(cable), status="LAYOUT", flags=["verify"])
    row.update(extra)
    return row


DEVICES = [
    # ---- drive: two mirrored side modules; each motor lead leaves through its own disconnect labeled with its name
    _d("W-DRV-FL", "frontLeft", "FRONT_LEFT", MOTOR, "DcMotorEx", "DRIVE_LEFT", "frontLeft",
       "goBILDA 5203 19.2:1 (312 rpm)", "Drive FL", "Power lead only: the encoder port carries the turret Through Bore"),
    _d("W-DRV-BL", "backLeft", "BACK_LEFT", MOTOR, "DcMotorEx", "DRIVE_LEFT", "backLeft",
       "goBILDA 5203 19.2:1 (312 rpm)", "Drive BL", "Power lead only (encoder not connected)"),
    _d("W-DRV-FR", "frontRight", "FRONT_RIGHT", MOTOR, "DcMotorEx", "DRIVE_RIGHT", "frontRight",
       "goBILDA 5203 19.2:1 (312 rpm)", "Drive FR", "Power lead only (encoder not connected)"),
    _d("W-DRV-BR", "backRight", "BACK_RIGHT", MOTOR, "DcMotorEx", "DRIVE_RIGHT", "backRight",
       "goBILDA 5203 19.2:1 (312 rpm)", "Drive BR", "Power lead only (encoder not connected)"),
    _d("W-TUR-ENC", "frontLeft", "TURRET_ENCODER_MOTOR", None, "DcMotorEx (encoder)", "TURRET", "QB-TURRET",
       "REV Through Bore V2 on a 64T gear", "Turret angle (read through frontLeft)",
       "Same configuration entry as the frontLeft motor; never reset this encoder", role="enc: turret"),
    # ---- shooter (rides the lift and the turret)
    _d("W-FLY-PWR", "flywheel", "FLYWHEEL", MOTOR, "DcMotorEx", "SHOOTER", "QB-SHOOTER",
       "goBILDA 5203-2402-0001 (1:1, 6000 rpm)", "Flywheel (main shaft 16T:24T; top roller at 0.900)"),
    _d("W-FLY-ENC", "flywheel", "FLYWHEEL", None, "DcMotorEx (encoder)", "SHOOTER", "QB-SHOOTER",
       "goBILDA 5203 encoder", "Flywheel speed", "Same configuration entry as the motor", role="enc"),
    _d("W-SPM-IN3", "hood", "HOOD", SERVO, "Servo", "SHOOTER", "QB-SHOOTER",
       "Axon MINI MK2", "Hood 45 to 80 deg (through SPM 3)", spm=3),
    _d("W-HOOD-FB", "hoodFeedback", "HOOD_FEEDBACK", ANALOG, "AnalogInput", "SHOOTER", "QB-SHOOTER",
       "Axon feedback", "Hood angle", "Y lead with wallLeft on CH analog 2-3"),
    _d("W-LL-USB", "limelight", "LIMELIGHT", None, "Limelight3A", "SHOOTER", "QB-SHOOTER",
       "Limelight 3A, portrait, 36 deg up, shooter plate L", "AprilTags: aim trim, pose fix",
       "Continuous-flex USB-C through the lift chain and the turret wrap; add it with Scan on the Driver Station"),
    # ---- turret (rides the lift)
    _d("W-SPM-IN1", "turretA", "TURRET_A", CR_SERVO, "CRServo", "TURRET", "QB-TURRET",
       "goBILDA 25-4 continuous", "Turret (through SPM 1)", spm=1),
    _d("W-SPM-IN2", "turretB", "TURRET_B", CR_SERVO, "CRServo", "TURRET", "QB-TURRET",
       "goBILDA 25-4 continuous", "Turret (through SPM 2)", spm=2),
    # ---- lift
    _d("W-LIFT-PWR", "lift", "LIFT", MOTOR, "DcMotorEx", "LIFT", "QB-LIFT",
       "goBILDA 5203-2402-0014 (13.7:1)", "Lift, 150 mm, starts on its lower stop"),
    _d("W-LIFT-ENC", "lift", "LIFT", None, "DcMotorEx (encoder)", "LIFT", "QB-LIFT",
       "goBILDA 5203 encoder", "Lift height", "Same configuration entry as the motor", role="enc"),
    # ---- intake
    _d("W-INT-PWR", "intake", "INTAKE", MOTOR, "DcMotorEx", "INTAKE", "QB-INTAKE",
       "goBILDA 5203-2402-0005 (5.2:1)", "Roller, mecanum ends, vectoring wheels"),
    _d("W-INT-ENC", "intake", "INTAKE", None, "DcMotorEx (encoder)", "INTAKE", "QB-INTAKE",
       "goBILDA 5203 encoder", "Roller speed (jam check)", "Same configuration entry as the motor", role="enc"),
    _d("W-S3", "s3Laser", "S3_LASER", ANALOG, "AnalogInput", "INTAKE", "QB-INTAKE",
       "goBILDA analog laser", "S3: FLOWER ball, wall stop",
       "First channel of the CH analog 0-1 connector (channel 1 was the retired visor feedback)"),
    # ---- indexer
    _d("W-IDX-PWR", "indexer", "INDEXER", MOTOR, "DcMotorEx", "INDEXER", "QB-INDEXER",
       "goBILDA 5203-2402-0003 (3.7:1)", "Lanes, column, pinch, kicker"),
    _d("W-IDX-ENC", "indexer", "INDEXER", None, "DcMotorEx (encoder)", "INDEXER", "QB-INDEXER",
       "goBILDA 5203 encoder", "Indexer speed (jam check)", "Same configuration entry as the motor", role="enc"),
    _d("W-GATE-SRV", "gate", "GATE", CR_SERVO, "CRServo", "INDEXER", "QB-INDEXER",
       "goBILDA 25-4 continuous", "Gate crank",
       "ContinuousRotationServo: the crank turns full circles"),
    _d("W-SPM-IN4", "escapement", "ESCAPEMENT", SERVO, "Servo", "INDEXER", "QB-INDEXER",
       "Axon MINI MK2 2004-0025-0001", "Escapement pads (through SPM 4): open 0 deg, clamped 12.81 deg",
       "SPM out 4 to the indexer joint J-IDX-ESC (W-ESC-SRV); program the Axon's power limit under 3 A",
       spm=4, renamed_from="visor"),
    _d("W-S1", "s1Color", "S1_COLOR", "RevColorSensorV3", "RevColorSensorV3", "INDEXER", "QB-INDEXER",
       "REV Color Sensor V3", "S1: entry count and type", "Alone on its bus"),
    _d("W-S2-RX", "s2Beam", "S2_BEAM", DIGITAL, "DigitalChannel", "INDEXER", "QB-INDEXER",
       "IR break-beam receiver", "S2: ball staged, shot edges", "Signal on the connector's second channel; pull-up"),
    _d("W-S2-TX", "", "", None, "", "INDEXER", "QB-INDEXER", "IR break-beam emitter", "S2 emitter power (3.3 V)",
       "No configuration entry (power only); CHANGING: R16 (a) moves it to an EH digital port", power_only=True,
       status="CHANGING"),
    # ---- FLOWER shovel (renamed from the retired swing-rake's swing servo)
    _d("W-SPM-IN5", "shovel", "SHOVEL", SERVO, "Servo", "SHOVEL", "QB-SHOVEL",
       "Axon MINI MK2 (v1; the v2 actuator " + WAIT_SHOVEL + ")", "FLOWER shovel, FLOWER only (through SPM 5)",
       "CAD name: FLOWER swing; the v2 actuator and port " + WAIT_SHOVEL, spm=5, renamed_from="flowerSwing",
       status="CHANGING"),
    _d("W-SWING-FB", "shovelFeedback", "SHOVEL_FEEDBACK", ANALOG, "AnalogInput", "SHOVEL", "QB-SHOVEL",
       "Axon feedback (v1)", "Shovel angle",
       "Y lead with wallRight on EH analog 0-1; CAD name: FLOWER swing feedback; v2 feedback " + WAIT_SHOVEL,
       renamed_from="flowerSwingFeedback", status="CHANGING"),
    # ---- electronics and sensing on the chassis (leads plug straight into the hubs)
    _d("W-PINPOINT", "pinpoint", "PINPOINT", "goBILDAPinpoint", "GoBildaPinpointDriver", "ELECTRONICS", "",
       "goBILDA Pinpoint, 2 pods", "Pose", "On the belly; the pods plug into the Pinpoint"),
    _d("W-LED", "led", "LED", SERVO, "Servo", "ELECTRONICS", "", "goBILDA RGB indicator", "Driver LED (PWM color)"),
    _d(None, "imu", "IMU", "ControlHubImuBHI260AP", "IMU", "ELECTRONICS", "", "Control Hub IMU",
       "Heading cross-check, tilt", "Inside the Control Hub: no lead [VERIFY the IMU chip on the hub]",
       internal=True, hub_port="CH I2C0"),
    _d("W-CAM-USB", "Webcam 1", "WEBCAM", None, "WebcamName", "SENSING", "", "UVC webcam", "Ball finding, G408 guard",
       "Front frame; add it with Scan on the Driver Station"),
    _d("W-WALL-F", "wallFront", "WALL_FRONT", "REV_VL53L0X_RANGE_SENSOR", "Rev2mDistanceSensor", "SENSING", "",
       "REV 2m Distance Sensor", "Front wall range", "Alone on its bus"),
    _d("W-WALL-L", "wallLeft", "WALL_LEFT", ANALOG, "AnalogInput", "SENSING", "", "goBILDA laser, analog",
       "Left wall range", "Y lead with hoodFeedback on CH analog 2-3"),
    _d("W-WALL-R", "wallRight", "WALL_RIGHT", ANALOG, "AnalogInput", "SENSING", "", "goBILDA laser, analog",
       "Right wall range", "Y lead with shovelFeedback on EH analog 0-1"),
    _d("W-WALL-B", "wallRear", "WALL_REAR", ANALOG, "AnalogInput", "SENSING", "", "goBILDA laser, analog",
       "Rear wall range", "Second channel of the EH analog 2-3 connector (channel 2 was the retired FLOWER bolt feedback)"),
]


def parse_hub_port(text):
    """'CH D4-5' -> ('CH', 'DIGITAL', 4, 5); None if the text is not a hub device port."""
    m = HUB_PORT.match(text.strip())
    if not m:
        return None
    hub, letter, a, b = m.group(1), m.group(2), int(m.group(3)), m.group(4)
    return hub, KIND_OF[letter], a, int(b) if b is not None else a


def by_cable():
    return {d["cable"]: d for d in DEVICES if d["cable"] is not None}


def join(cad_cables):
    """Join DEVICES with the CAD wiring snapshot (check C5). cad_cables: {cable id: sorted list of the run names it
    passes through}. Returns (rows, errors, warnings). Each row is a device row plus hub, kind, port, port_hi, and
    the CAD runs."""
    errors, warnings, rows = [], [], []
    devices = by_cable()
    for cid in sorted(cad_cables):
        if cid in devices or cid in NOT_HUB_LEADS:
            continue
        errors.append("C5: CAD cable %s has no device row in devices.py and is not a known non-hub lead" % cid)
    for cid in sorted(NOT_HUB_LEADS):
        if cid not in cad_cables:
            warnings.append("C5: non-hub lead %s is not in the CAD wiring snapshot (dropped by the CAD?)" % cid)
    for dev in DEVICES:
        row = dict(dev)
        if dev["internal"]:
            text = dev["hub_port"]
            row["cad_runs"] = []
        else:
            cid = dev["cable"]
            if cid not in cad_cables:
                if dev["retired"]:
                    warnings.append("C5: retired %s (%s) is no longer in the CAD: drop its row" % (cid, dev["part"]))
                    continue
                errors.append("C5: devices.py row %s (%s) has no cable in the CAD wiring snapshot"
                              % (cid, dev["name"] or dev["job"]))
                continue
            if dev["retired"]:
                warnings.append("C5: %s (%s) is still wired in the CAD but retired in the code" % (cid, dev["part"]))
            text = dev["hub_port"]
            row["cad_runs"] = list(cad_cables[cid])
        if not text:
            errors.append("C5: %s has no hub port" % (dev["cable"] or dev["name"]))
            continue
        parsed = parse_hub_port(text)
        if parsed is None:
            errors.append("C5: %s hub port %r is not a hub device port" % (dev["cable"] or dev["name"], text))
            continue
        row.update(hub=parsed[0], kind=parsed[1], port=parsed[2], port_hi=parsed[3])
        rows.append(row)
    rows.sort(key=_row_order)
    return rows, errors, warnings


_KIND_ORDER = ["MOTOR", "ENCODER", "SERVO", "ANALOG", "DIGITAL", "I2C", "USB"]


def _row_order(row):
    return (0 if row["hub"] == "CH" else 1, _KIND_ORDER.index(row["kind"]), row["port"], row["role"])


def check_rows(rows):
    """C5 on joined rows: ports used once, element fits kind, counts per hub and SPM, unique Java identifiers, no
    switches (rule 20). Returns (errors, warnings)."""
    errors, warnings = [], []
    used = {}
    counts = {}
    spm = set()
    names = {}
    for r in rows:
        if r["retired"]:
            continue
        for p in range(r["port"], r["port_hi"] + 1):
            slot = (r["hub"], r["kind"], p)
            if slot in used:
                errors.append("C5: %s %s %d is used twice (%s and %s)" % (r["hub"], r["kind"], p, used[slot],
                                                                         r["cable"]))
            used[slot] = r["cable"]
        counts[(r["hub"], r["kind"])] = counts.get((r["hub"], r["kind"]), 0) + 1
        if r["kind"] not in XML_FOR_KIND or r["xml"] not in XML_FOR_KIND[r["kind"]]:
            if not (r["power_only"] or r["kind"] in ("USB", "ENCODER")):
                errors.append("C5: %s is %s on a %s port" % (r["name"], r["xml"], r["kind"]))
        if r["spm"] is not None:
            spm.add(r["spm"])
        low = (r["name"] + " " + r["job"]).lower()
        if any(w in low.split() or w in r["name"].lower() for w in SWITCH_WORDS):
            errors.append("C5: %s looks like a limit or zero switch (rule 20: hard stops only)" % r["name"])
        if r["name"] and not r["role"] and not r["power_only"]:
            if r["name"] in names:
                errors.append("C5: configuration name %s is used twice" % r["name"])
            names[r["name"]] = r
            if r["kind"] != "USB" and not re.match(r"^[a-z][A-Za-z0-9]*$", r["name"]):
                errors.append("C5: configuration name %r is not a Java identifier" % r["name"])
        if r["const"] and not re.match(r"^[A-Z][A-Z0-9_]*$", r["const"]):
            errors.append("C5: Java constant %r is not UPPER_SNAKE" % r["const"])
    for (hub, kind), n in sorted(counts.items()):
        limit = HUB_LIMITS.get(kind)
        if kind == "ANALOG":
            n = len({p for (h, k, p) in used if h == hub and k == kind})
        if limit is not None and n > limit and kind != "DIGITAL":
            errors.append("C5: %s has %d %s ports in use (limit %d)" % (hub, n, kind, limit))
    if len(spm) > SPM_CHANNELS:
        errors.append("C5: %d SPM channels in use (limit %d)" % (len(spm), SPM_CHANNELS))
    return errors, warnings


def wiring_rule_problems(rows):
    """Rules 15 and 21 (the skeleton's ModuleWiring): every lead of a non-chassis module leaves through a labeled
    disconnect named QB-<MODULE> (shared) or the lead's configuration name (one per lead); a module uses one layout;
    chassis leads name no disconnect. Returns a list of problems (empty when the plan complies)."""
    out = []
    per_lead_owner = {}
    by_module = {}
    for r in rows:
        if r["retired"] or r["internal"]:
            continue
        label = r["name"] or r["job"]
        where = "lead '%s' (%s %s %d)" % (label, r.get("hub", "?"), r.get("kind", "?"), r.get("port", -1))
        module = r.get("module") or ""
        disc = r.get("disconnect") or ""
        if not module:
            out.append(where + " has no module")
            continue
        if module in CHASSIS_MODULES:
            if disc:
                out.append(where + " is a chassis lead (%s) but names the disconnect '%s'" % (module, disc))
            continue
        if not disc:
            out.append(where + " in module %s has no labeled disconnect (rule 15)" % module)
            continue
        shared = disc == "QB-" + module
        per_lead = disc == r["name"]
        if not shared and not per_lead:
            out.append(where + " in module %s passes the disconnect '%s', which is neither 'QB-%s' nor the lead's "
                       "configuration name '%s' (rule 21)" % (module, disc, module, r["name"]))
            continue
        if per_lead:
            key = disc
            if key in per_lead_owner:
                out.append(where + " shares the per-lead disconnect '%s' with %s" % (disc, per_lead_owner[key]))
                continue
            per_lead_owner[key] = where
        by_module.setdefault(module, []).append(shared)
    for module, kinds in by_module.items():
        if any(kinds) and not all(kinds):
            out.append("module %s mixes its shared disconnect 'QB-%s' (%d leads) with per-lead disconnects (%d leads):"
                       " use one layout (rule 15)" % (module, module, sum(kinds), len(kinds) - sum(kinds)))
    return out


def limelight_rides_turret(rows, cad_cables):
    """The Limelight USB rides the turret with the shooter module: a SHOOTER USB lead through QB-SHOOTER, and in the CAD
    its cable shares a run with another SHOOTER lead (the lift-deck run up to the turret)."""
    probs = []
    ll = [r for r in rows if r["name"] == "limelight"]
    if len(ll) != 1:
        return ["the limelight row is missing or doubled"]
    r = ll[0]
    if r["module"] != "SHOOTER" or r["disconnect"] != "QB-SHOOTER" or r["kind"] != "USB":
        probs.append("limelight must be a SHOOTER USB lead through QB-SHOOTER")
    shooter_cables = {x["cable"] for x in rows if x["module"] == "SHOOTER" and x["cable"] != r["cable"]}
    runs = set(cad_cables.get(r["cable"], []))
    shared = [cid for cid in shooter_cables if runs & set(cad_cables.get(cid, []))]
    if not shared:
        probs.append("CAD cable %s shares no run with another SHOOTER lead (it must ride up with the turret)"
                     % r["cable"])
    return probs
