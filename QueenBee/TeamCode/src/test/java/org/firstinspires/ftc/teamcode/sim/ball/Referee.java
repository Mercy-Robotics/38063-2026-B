package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

/**
 * The match sim's referee (TEST-PLAN.md 6.5) for the TeleOp scenarios: a subset of Table 10-2 and the foul flags the
 * M5 gates name. Truth only.
 *
 * <p>Points (manual Table 10-2): HIVE TIP 20 (each TIP of the alliance's HIVE caused by a ball, all match), 2 for each
 * POLLEN or NECTAR in the alliance HIVE's up CELL at 0:00, TELEOP PARK 5 (the robot at least partly in its own LOADING
 * ZONE at 0:00), GARDEN 1 for each ball at least partly in the alliance's GARDEN at 0:00. FLOWER ownership and the
 * Bottom NECTAR Bonus are not modeled (the scenarios place no NECTAR in a FLOWER): 0, and the report says so.
 *
 * <p>Fouls, flagged with the time of the first step of each episode:
 * <ul>
 * <li><b>G403</b>: any powered motion in the transition (a TeleOp-only run marks its INIT as the transition);</li>
 * <li><b>G404</b>: any powered motion, or the chassis still moving, at or after 0:00;</li>
 * <li><b>G407</b>: more than 4 balls CONTROLLED: the path plus the shovel bed (a lifted FLOWER stack counts in full,
 * transitive CONTROL);</li>
 * <li><b>G408</b>: an opponent NECTAR in the path or on the bed;</li>
 * <li><b>G417</b>: the robot's footprint on a HIVE leg (only a launch into the up CELL may move a HIVE), or, with the
 * sim arena on, instead the robot in contact with the HIVE base (legs or foot bars) as the contact solver reports it;</li>
 * <li><b>G420</b> (arena only): a ram into an opponent at {@code RAM_MPS} or more, the sim's stand-in for a tipping or
 * entangling hit (2D physics cannot tip a robot);</li>
 * <li><b>G421</b> (arena only): a PIN of an opponent held longer than 3 s (the arena's {@code PinWatch} times it with the
 * manual's release rules); one episode per pin, and {@link #pinMajors} counts the MAJOR every 3 s.</li>
 * </ul>
 * The arena reports its robot contact once per physics step through {@link #contact}; without an arena G420 and G421
 * stay 0 and G417 is the footprint check alone; with one, G417 is the arena's HIVE contact alone.
 */
public final class Referee {
    /** Table 10-2 values (manual). */
    public static final int TIP_POINTS = 20;
    public static final int CELL_POINTS = 2;
    public static final int PARK_POINTS = 5;
    public static final int GARDEN_POINTS = 1;
    /** G407's limit (manual G407). */
    public static final int MAX_CONTROLLED = 4;
    /** Chassis speed and turn rate counted as moving at 0:00 (m/s, rad/s) [est]. */
    public static final double MOVING_MPS = 0.03;
    public static final double MOVING_RAD_PER_S = 0.05;

    /** Foul rules flagged. */
    public enum Rule { G403, G404, G407, G408, G417, G420, G421 }

    private static final Rule[] RULES = Rule.values();

    public final Alliance alliance;
    private final int[] episodes = new int[RULES.length];
    private final long[] firstNs = new long[RULES.length];
    private final boolean[] active = new boolean[RULES.length];
    /** Most balls CONTROLLED at once. */
    public int maxControlled;
    /** The arena saw our robot touching the HIVE base in its last step (read by the next {@link #step}). */
    private boolean hiveContact;
    /**
     * An arena reports contact: G417 then comes from its solver alone (the true frame legs and foot bars), not from the
     * footprint check, whose legs sit at each HIVE's CELL center rather than the shared frame's corners.
     */
    private boolean arena;
    /** Steps (arena) with our robot touching the HIVE base. */
    public long hiveContactSteps;
    /** MAJOR fouls from PINs over the limit: one per 3 s past it (manual G421). */
    public int pinMajors;

    // End-of-match assessment (filled by assessEnd).
    public boolean assessed;
    public int tips;
    public int cellBalls;
    public boolean parked;
    public int gardenBalls;

    public Referee(Alliance alliance) {
        this.alliance = alliance;
        for (int i = 0; i < firstNs.length; i++) {
            firstNs[i] = Long.MIN_VALUE;
        }
    }

    /** One physics step's checks. */
    void step(long nowNs, MatchTimeline clock, RobotTruth r, int controlled, int opponentNectar) {
        maxControlled = Math.max(maxControlled, controlled);
        boolean powered = r.anyPowered();
        flag(Rule.G403, clock.inTransition(nowNs) && powered, nowNs);
        boolean moving = Math.hypot(r.vxMps(), r.vyMps()) > MOVING_MPS || Math.abs(r.omegaRadPerS()) > MOVING_RAD_PER_S;
        flag(Rule.G404, clock.ended(nowNs) && (powered || moving), nowNs);
        flag(Rule.G407, controlled > MAX_CONTROLLED, nowNs);
        flag(Rule.G408, opponentNectar > 0, nowNs);
        flag(Rule.G417, arena ? hiveContact : onHiveLeg(r), nowNs);
    }

    /**
     * The sim arena's robot contact for its physics step ending at {@code nowNs}: our robot touches the HIVE base
     * ({@code hive}, checked as G417 from the next step on), rams an opponent ({@code ram}, G420), and holds a PIN past the
     * limit ({@code pinOver}, G421); {@code majors} is the PIN watch's MAJOR count so far.
     */
    public void contact(long nowNs, boolean hive, boolean ram, boolean pinOver, int majors) {
        arena = true;
        hiveContact = hive;
        if (hive) {
            hiveContactSteps++;
        }
        flag(Rule.G420, ram, nowNs);
        flag(Rule.G421, pinOver, nowNs);
        pinMajors = Math.max(pinMajors, majors);
    }

    private void flag(Rule rule, boolean on, long nowNs) {
        int i = rule.ordinal();
        if (on && !active[i]) {
            episodes[i]++;
            if (firstNs[i] == Long.MIN_VALUE) {
                firstNs[i] = nowNs;
            }
        }
        active[i] = on;
    }

    /** Episodes of a rule so far. */
    public int fouls(Rule rule) {
        return episodes[rule.ordinal()];
    }

    /** First time a rule was flagged (ns), or {@link Long#MIN_VALUE}. */
    public long firstNs(Rule rule) {
        return firstNs[rule.ordinal()];
    }

    /** Episodes of every rule. */
    public int totalFouls() {
        int n = 0;
        for (int e : episodes) {
            n += e;
        }
        return n;
    }

    private static final double[] LEG_CENTERS_X = {FieldConfig.HIVE_RED_CENTER_X_M, FieldConfig.HIVE_BLUE_CENTER_X_M};

    /** True when the robot's footprint touches a HIVE leg (either HIVE). */
    public static boolean onHiveLeg(RobotTruth r) {
        double c = StrictMath.cos(r.headingRad());
        double s = StrictMath.sin(r.headingRad());
        double half = IntakeCapture.HALF_LENGTH_M;
        double leg = FieldConfig.HIVE_LEG_SIZE_M;
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double hx = FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 - leg / 2.0;
        double hy = FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 - leg / 2.0;
        for (double cx : LEG_CENTERS_X) {
            for (int sx = -1; sx <= 1; sx += 2) {
                for (int sy = -1; sy <= 1; sy += 2) {
                    double dx = cx + sx * hx - r.xM();
                    double dy = mid + sy * hy - r.yM();
                    double fx = c * dx + s * dy;
                    double fy = -s * dx + c * dy;
                    if (Math.abs(fx) <= half + leg / 2.0 && Math.abs(fy) <= half + leg / 2.0) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    /** True when the robot is at least partly in its own LOADING ZONE (the blue zone is the red one's half-turn image). */
    public static boolean inOwnLoadingZone(RobotTruth r, Alliance a) {
        double x = r.xM();
        double y = r.yM();
        if (a == Alliance.BLUE) {
            x = FieldConfig.FIELD_SIZE_M - x;
            y = FieldConfig.FIELD_SIZE_M - y;
        }
        double half = IntakeCapture.HALF_LENGTH_M * Math.sqrt(2.0);   // the footprint's far corner, any heading
        double c = StrictMath.cos(r.headingRad());
        double s = StrictMath.sin(r.headingRad());
        // any footprint corner inside the zone rectangle, or the zone's nearest point inside the footprint
        double h = IntakeCapture.HALF_LENGTH_M;
        for (int i = 0; i < 4; i++) {
            double lx = (i & 1) == 0 ? -h : h;
            double ly = (i & 2) == 0 ? -h : h;
            double px = x + lx * c - ly * s;
            double py = y + lx * s + ly * c;
            if (px >= FieldConfig.ZONE_LOADING_RED_X_MIN_M && px <= FieldConfig.ZONE_LOADING_RED_X_MAX_M
                    && py >= FieldConfig.ZONE_LOADING_RED_Y_MIN_M && py <= FieldConfig.ZONE_LOADING_RED_Y_MAX_M) {
                return true;
            }
        }
        double nx = Math.max(FieldConfig.ZONE_LOADING_RED_X_MIN_M, Math.min(FieldConfig.ZONE_LOADING_RED_X_MAX_M, x));
        double ny = Math.max(FieldConfig.ZONE_LOADING_RED_Y_MIN_M, Math.min(FieldConfig.ZONE_LOADING_RED_Y_MAX_M, y));
        double dx = nx - x;
        double dy = ny - y;
        double fx = c * dx + s * dy;
        double fy = -s * dx + c * dy;
        return Math.abs(fx) <= h && Math.abs(fy) <= h && Math.hypot(dx, dy) <= half;
    }

    /** True when a floor ball is at least partly in an alliance's GARDEN (the blue one is the half-turn image). */
    public static boolean inGarden(Ball b, Alliance a) {
        double x = b.x;
        double y = b.y;
        if (a == Alliance.BLUE) {
            x = FieldConfig.FIELD_SIZE_M - x;
            y = FieldConfig.FIELD_SIZE_M - y;
        }
        double r = b.radius();
        return x + r >= FieldConfig.ZONE_GARDEN_RED_X_MIN_M && x - r <= FieldConfig.ZONE_GARDEN_RED_X_MAX_M
                && y + r >= FieldConfig.ZONE_GARDEN_RED_Y_MIN_M && y - r <= FieldConfig.ZONE_GARDEN_RED_Y_MAX_M;
    }

    /** The end-of-match assessment (at rest after 0:00). */
    void assessEnd(BallWorld w, long nowNs) {
        int hive = alliance == Alliance.RED ? Hives.RED : Hives.BLUE;
        tips = w.hives().tipsBy(hive);
        cellBalls = w.hives().upCellCount(hive, nowNs);
        parked = inOwnLoadingZone(w.robot(), alliance);
        gardenBalls = 0;
        for (int i = 0; i < w.size(); i++) {
            Ball b = w.ball(i);
            if (b.where == Ball.Where.FLOOR && inGarden(b, alliance)) {
                gardenBalls++;
            }
        }
        assessed = true;
    }

    /** Our alliance's points from the modeled Table 10-2 items. */
    public int points() {
        return TIP_POINTS * tips + CELL_POINTS * cellBalls + (parked ? PARK_POINTS : 0) + GARDEN_POINTS * gardenBalls;
    }

    /** The per-match report (Markdown). */
    public String report(String run, BallWorld w) {
        StringBuilder sb = new StringBuilder();
        sb.append("# Referee report: ").append(run).append("\n\n");
        sb.append("Alliance ").append(alliance).append(". Table 10-2 subset (FLOWER items not modeled).\n\n");
        sb.append("| Item | Count | Points |\n|---|---|---|\n");
        sb.append("| HIVE TIP | ").append(tips).append(" | ").append(TIP_POINTS * tips).append(" |\n");
        sb.append("| Up CELL at 0:00 | ").append(cellBalls).append(" | ").append(CELL_POINTS * cellBalls).append(" |\n");
        sb.append("| TELEOP PARK | ").append(parked ? 1 : 0).append(" | ").append(parked ? PARK_POINTS : 0).append(" |\n");
        sb.append("| GARDEN | ").append(gardenBalls).append(" | ").append(GARDEN_POINTS * gardenBalls).append(" |\n");
        sb.append("| FLOWER | not modeled | 0 |\n");
        sb.append("| **Total** | | **").append(points()).append("** |\n\n");
        sb.append("| Foul | Episodes | First (s) |\n|---|---|---|\n");
        for (Rule rule : RULES) {
            long f = firstNs(rule);
            sb.append("| ").append(rule).append(" | ").append(fouls(rule)).append(" | ")
                    .append(f == Long.MIN_VALUE ? "-" : String.format(java.util.Locale.ROOT, "%.3f", f * 1e-9))
                    .append(" |\n");
        }
        sb.append("\nShots: ").append(w.launcher().launches).append(" fired, ").append(w.launcher().made)
                .append(" in the CELL. Captures: ").append(w.capture().captured).append(", missed draws ")
                .append(w.capture().missed).append(". FLOWER drains: ").append(w.drain().drainedTotal)
                .append(". Most CONTROLLED at once: ").append(maxControlled).append(".\n");
        return sb.toString();
    }

    /** Writes the report under {@code dir} as {@code <run>-referee.md}; returns the file. */
    public File write(File dir, String run, BallWorld w) throws IOException {
        Files.createDirectories(dir.toPath());
        File f = new File(dir, run + "-referee.md");
        Files.write(f.toPath(), report(run, w).getBytes(StandardCharsets.UTF_8));
        return f;
    }
}
