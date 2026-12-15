package org.firstinspires.ftc.teamcode.superstructure;

/**
 * Every interlock and rule refusal by name (ARCHITECTURE.md 10.4; M5-PLAN.md 5.3 for the shovel v2 rows; the
 * {@code RuleGuards} match rules; PORT-MAP.md 8.2 for the dock refusals). One code per refusal: {@link #code} is the
 * stable number written to the log and shown with the Driver Station line, so a code is never reused or renumbered
 * (append new ones at the end with the next free code). {@code Interlocks} logs each one once per episode and keeps the
 * newest per goal in {@link SuperState#refusal}. The shovel is FLOWER only (never a floor scoop); its rows carry
 * [VERIFY SHOVEL-v2] while SHOVEL-SPEC-v2 is provisional.
 */
public enum Refusal {
    /** Nothing refused. */
    NONE(0, "ok"),

    // ---- ARCHITECTURE.md 10.4 rows
    /** No turret aim power and no shot without a valid zero (amber LED). */
    ZERO_INVALID(1, "turret zero invalid"),
    /** A turret setpoint outside the unwrapped -190 to +190 deg travel. */
    TURRET_TRAVEL(2, "turret travel limit"),
    /** G407: 4 held (3 with S2_FAULT); the intake refuses. */
    COUNT_FULL(3, "4 balls held (G407)"),
    /** S2_FAULT: the count cap is 3 and FLOWER pulls are refused. */
    S2_FAULT(4, "S2 fault: count capped at 3"),
    /** FLOWER_PULL_ENABLED is off (pit switch or a rule change). */
    FLOWER_PULL_OFF(5, "FLOWER pull off"),
    /** A FLOWER pull needs an empty robot (G407 with the transitive stack). */
    FLOWER_NOT_EMPTY(6, "FLOWER pull needs 0 balls"),
    /** The pull target is not a FLOWER from FieldConfig (the shovel is never a floor intake). */
    FLOWER_NOT_TARGET(7, "not at a FLOWER"),
    /** G418: POLLEN only from the bottom, never forcing NECTAR out (the webcam NECTAR check). */
    FLOWER_NECTAR_SEEN(8, "NECTAR on the FLOWER (G418)"),
    /** QA-04: no pull from a column with opponent NECTAR. */
    FLOWER_OPPONENT_NECTAR(9, "opponent NECTAR on the column"),
    /** QA-05: no pull in the last 60 s plus the margin. */
    FLOWER_LAST_60S(10, "no FLOWER pull in the last 60 s"),
    /** G35: under MATCH_LOCK the pull waits for the recorded shovel bench test. */
    FLOWER_BENCH_NOT_PASSED(11, "shovel bench test not recorded"),
    /** The FLOWER lob: last 60 s plus the margin only, docked pose, bench gate (9.5). */
    LOB_NOT_ALLOWED(12, "lob not allowed now"),
    /** No feeding while the lift moves. */
    LIFT_MOVING(13, "lift moving"),
    /** The lift is not down while the shovel is out of STOW and GATE (clearance rule CI-1). */
    LIFT_NOT_DOWN(14, "lift not down"),
    /** G407 possession: the mouth closes at 4 held. */
    POSSESSION(15, "mouth closed (G407)"),
    /** G403: no powered motion in the AUTO to TeleOp transition. */
    G403_TRANSITION(16, "match transition (G403)"),
    /** G404: everything stopped at 0:00. */
    G404_END(17, "match end (G404)"),
    /** G409: no shots while our HIVE tips; intake off near the HIVE in the fall window. */
    G409_HIVE_TIP(18, "HIVE tipping (G409)"),
    /** G417: only our own up CELL. */
    G417_TARGET(19, "not our up CELL (G417)"),
    /** G410: NECTAR into a FLOWER only after the 1:00 chime plus the margin. */
    G410_NECTAR_UNLOCK(20, "NECTAR locked until 1:00 (G410)"),
    /** G402: AUTO keeps the footprint on our half. */
    G402_AUTO_HALF(21, "AUTO half (G402)"),
    /** FAULT_RANGE: a mechanism read past its hard stop; no power until re-homed. */
    RANGE_LATCH(22, "range fault latched"),
    /** DegradedModes: a missing or faulted device this goal needs. */
    DEVICE_MISSING(23, "device missing"),
    /** EH_LOST: lift, flywheel, intake, indexer, and shovel held; goals refused. */
    EH_LOST(24, "Expansion Hub lost"),
    /** GATE_FAULT: no feeding until the gate crank is re-phased. */
    GATE_FAULT(25, "gate fault"),
    /** A JamWatch JAM or its fault after 3 tries. */
    JAM(26, "jam"),
    /** A DISABLE_ pit switch turns this mechanism off. */
    PIT_DISABLED(27, "pit switch off"),
    /** A wait ran out (every wait has a timeout). */
    WAIT_TIMEOUT(28, "timed out"),
    /** The fire gate refused (its own FireReason names why). */
    FIRE_GATE(29, "fire gate"),
    /** HOLD FIRE is held, or the goal holds fire. */
    HOLD_FIRE(30, "hold fire"),

    // ---- shovel v2 rows (M5-PLAN.md 5.3) [VERIFY SHOVEL-v2]
    /** SWEEP only with the FLOWER at least the deploy standoff farther out than docked, plus the sensor tolerance. */
    SHOVEL_DEPLOY_STANDOFF(40, "FLOWER too close to swing"),
    /** While docked the only bail move is DRAIN to INSERT; GATE never while docked. */
    SHOVEL_DOCKED_MOVE(41, "docked: only DRAIN to INSERT"),
    /** SEAT only within the lateral offset and yaw gates (spec F8). */
    SHOVEL_DOCK_GATE(42, "not lined up to seat"),
    /** No SEAT or DRAIN unless both corner pockets are known empty (spec decision 18.4 (a)). */
    SHOVEL_POCKET(43, "corner pocket not known empty"),
    /** COLLECT needs the shovel at STOW (the mouth open). */
    SHOVEL_MOUTH_CLOSED(44, "shovel not stowed"),
    /** DRAIN only with the intake roller running forward first. */
    SHOVEL_ROLLER_OFF(45, "roller not running"),
    /** The lift moves only with the shovel at STOW or GATE. */
    LIFT_SHOVEL_OUT(46, "shovel out: lift held"),
    /** The turret re-home waits unless the shovel is at STOW or GATE (G20). */
    REHOME_SHOVEL_OUT(47, "shovel out: re-home waits"),
    /** No feed while the shovel is SWEEP, INSERT, or DRAIN, or docked for a pull (G21). */
    SHOT_SHOVEL_OUT(48, "shovel out: no shot"),
    /** The FLOWER lob docks with the shovel at STOW only. */
    LOB_SHOVEL_NOT_STOWED(49, "lob needs the shovel stowed"),
    /** The forced park cancelled or cut short a pull. */
    SHOVEL_FORCED_PARK(50, "forced park: shovel retracts"),
    /** The shovel feedback is missing or out of its band, a seat or move timed out, or the hub slipped. */
    SHOVEL_FAULT(51, "shovel fault"),

    // ---- dock and assist refusals (PORT-MAP.md 8.2; G24)
    /** No usable pose (trust LOST, heading SUSPECT, HEADING_DISAGREE, or ODOM_UNRELIABLE): zero assist power. */
    NO_POSE(60, "position unknown"),
    /** The element is out of the assist's reach. */
    TOO_FAR(61, "too far"),
    /** The lift is up (assists need it down). */
    LIFT_UP(62, "lift up"),
    /** AUTO only: the target is on the wrong half (G402). */
    WRONG_HALF(63, "wrong half"),
    /** The dock did not seat in time. */
    DOCK_TIMEOUT(64, "dock timed out");

    /** The stable log code. */
    public final int code;
    /** Short Driver Station words (lower case, no trailing period). */
    public final String text;

    Refusal(int code, String text) {
        this.code = code;
        this.text = text;
    }

    /** One past the largest code. */
    public static final int MAX_CODE = 65;

    private static final Refusal[] BY_CODE = new Refusal[MAX_CODE];

    static {
        for (Refusal r : values()) {
            BY_CODE[r.code] = r;
        }
    }

    /** The refusal of a logged code, or {@link #NONE} for an unknown code. No allocation. */
    public static Refusal of(int code) {
        Refusal r = code >= 0 && code < MAX_CODE ? BY_CODE[code] : null;
        return r == null ? NONE : r;
    }
}
