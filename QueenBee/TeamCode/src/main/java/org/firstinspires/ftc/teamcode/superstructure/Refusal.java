package org.firstinspires.ftc.teamcode.superstructure;

/**
 * Every interlock and rule refusal by name. {@link #code} goes into the log and on the Driver Station: never reuse or
 * renumber one; append with the next free code.
 */
public enum Refusal {
    NONE(0, "ok"),

    ZERO_INVALID(1, "turret zero invalid"),
    TURRET_TRAVEL(2, "turret travel limit"),
    COUNT_FULL(3, "4 balls held (G407)"),
    /** The count cap is 3 and FLOWER pulls are refused. */
    S2_FAULT(4, "S2 fault: count capped at 3"),
    FLOWER_PULL_OFF(5, "FLOWER pull off"),
    FLOWER_NOT_EMPTY(6, "FLOWER pull needs 0 balls"),
    FLOWER_NOT_TARGET(7, "not at a FLOWER"),
    FLOWER_NECTAR_SEEN(8, "NECTAR on the FLOWER (G418)"),
    FLOWER_OPPONENT_NECTAR(9, "opponent NECTAR on the column"),
    /** No pull in the last 60 s plus the margin. */
    FLOWER_LAST_60S(10, "no FLOWER pull in the last 60 s"),
    /** An event build waits for the recorded shovel bench test. */
    FLOWER_BENCH_NOT_PASSED(11, "shovel bench test not recorded"),
    /** Only in the last 60 s plus the margin, docked. */
    LOB_NOT_ALLOWED(12, "lob not allowed now"),
    LIFT_MOVING(13, "lift moving"),
    /** The lift must be down while the shovel is out. */
    LIFT_NOT_DOWN(14, "lift not down"),
    POSSESSION(15, "mouth closed (G407)"),
    G403_TRANSITION(16, "match transition (G403)"),
    G404_END(17, "match end (G404)"),
    /** No shots while our HIVE tips; intake off near the HIVE. */
    G409_HIVE_TIP(18, "HIVE tipping (G409)"),
    G417_TARGET(19, "not our up CELL (G417)"),
    G410_NECTAR_UNLOCK(20, "NECTAR locked until 1:00 (G410)"),
    G402_AUTO_HALF(21, "AUTO half (G402)"),
    /** Read past the hard stop; no power until re-homed. */
    RANGE_LATCH(22, "range fault latched"),
    DEVICE_MISSING(23, "device missing"),
    EH_LOST(24, "Expansion Hub lost"),
    /** The gate crank gave up, until the driver presses the indexer reverse (Y). */
    GATE_FAULT(25, "gate stuck or no ball: Y to retry"),
    JAM(26, "jam"),
    PIT_DISABLED(27, "pit switch off"),
    WAIT_TIMEOUT(28, "timed out"),
    FIRE_GATE(29, "fire gate"),
    HOLD_FIRE(30, "hold fire"),

    /** The swing needs the FLOWER farther out than docked. */
    SHOVEL_DEPLOY_STANDOFF(40, "FLOWER too close to swing"),
    SHOVEL_DOCKED_MOVE(41, "docked: only DRAIN to INSERT"),
    SHOVEL_DOCK_GATE(42, "not lined up to seat"),
    /** Both corner pockets must be known empty. */
    SHOVEL_POCKET(43, "corner pocket not known empty"),
    SHOVEL_MOUTH_CLOSED(44, "shovel not stowed"),
    SHOVEL_ROLLER_OFF(45, "roller not running"),
    LIFT_SHOVEL_OUT(46, "shovel out: lift held"),
    REHOME_SHOVEL_OUT(47, "shovel out: re-home waits"),
    SHOT_SHOVEL_OUT(48, "shovel out: no shot"),
    LOB_SHOVEL_NOT_STOWED(49, "lob needs the shovel stowed"),
    SHOVEL_FORCED_PARK(50, "forced park: shovel retracts"),
    /** Feedback missing or out of band, a move timed out, or the hub slipped. */
    SHOVEL_FAULT(51, "shovel fault"),

    /** No usable pose: zero assist power. */
    NO_POSE(60, "position unknown"),
    TOO_FAR(61, "too far"),
    LIFT_UP(62, "lift up"),
    WRONG_HALF(63, "wrong half"),
    DOCK_TIMEOUT(64, "dock timed out");

    public final int code;
    public final String text;

    Refusal(int code, String text) {
        this.code = code;
        this.text = text;
    }

    public static final int MAX_CODE = 65;

    private static final Refusal[] BY_CODE = new Refusal[MAX_CODE];

    static {
        for (Refusal r : values()) {
            BY_CODE[r.code] = r;
        }
    }

    /** The refusal of a logged code; NONE for an unknown one. */
    public static Refusal of(int code) {
        Refusal r = code >= 0 && code < MAX_CODE ? BY_CODE[code] : null;
        return r == null ? NONE : r;
    }
}
