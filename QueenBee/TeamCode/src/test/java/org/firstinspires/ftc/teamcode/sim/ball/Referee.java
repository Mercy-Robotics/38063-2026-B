package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimTruth;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

/**
 * Match referee, truth only: Table 10-2 points (TIP 20, up-CELL balls 2, TELEOP PARK 5, GARDEN 1; no FLOWER
 * scoring) and fouls G403, G404, G407, G408, G417, plus G420 and G421 with the arena and G405, G409, G410, and G418
 * with the live balls.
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
    public enum Rule { G403, G404, G405, G407, G408, G409, G410, G417, G418, G420, G421 }

    /** Table 10-4: a MAJOR FOUL, to the opponent. */
    public static final int MAJOR = 20;

    private static final Rule[] RULES = Rule.values();

    public final Alliance alliance;
    private final int[] episodes = new int[RULES.length];
    private final long[] firstNs = new long[RULES.length];
    private final boolean[] active = new boolean[RULES.length];
    /** Most balls CONTROLLED at once. */
    public int maxControlled;
    /** The arena saw our robot touching the HIVE base in its last step (read by the next {@link #step}). */
    private boolean hiveContact;
    /** With an arena, G417 comes from its contact solver, not the footprint check. */
    private boolean arena;
    /** Steps (arena) with our robot touching the HIVE base. */
    public long hiveContactSteps;
    /** One MAJOR per 3 s of PIN past the limit (G421). */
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
     * Arena contact for the step ending at {@code nowNs}: HIVE base (G417), ram (G420), pin over the limit (G421).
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
        if (rule == Rule.G407 && on != active[i]) {
            System.out.printf("G407EV %s %.3f%n", on ? "start" : "end", nowNs * 1e-9);
        }
        active[i] = on;
    }

    /** The live balls' fouls for the step ending at {@code nowNs}. */
    void balls(long nowNs, MatchTimeline clock, AirPhysics air) {
        flag(Rule.G409, air.caughtSpill, nowNs);
        count(Rule.G405, air.ejected, nowNs);
        count(Rule.G418, air.nectarOut, nowNs);
        long end = clock.endNs();
        if (end == MatchTimeline.UNSET || nowNs < end - 60_000_000_000L) {
            count(Rule.G410, episodes[Rule.G410.ordinal()] + air.nectarIn - nectarIn, nowNs);
        }
        nectarIn = air.nectarIn;
    }

    private int nectarIn;

    private void count(Rule rule, int n, long nowNs) {
        int i = rule.ordinal();
        if (n > episodes[i] && firstNs[i] == Long.MIN_VALUE) {
            firstNs[i] = nowNs;
        }
        episodes[i] = n;
    }

    /**
     * Points to the opponent (manual TU16, section 11.4): a MAJOR for each G410 NECTAR and each 3 s of PIN. G403, G404,
     * G407, G417, G418, and G420 are a verbal warning, then one MAJOR per MATCH if STRATEGIC, read strictly as the
     * second time. G408 and G409 only bring a YELLOW CARD ({@link #yellowCard}). G405 is for a deliberate ejection, and
     * {@code AirPhysics.ejected} counts balls swept out by driving, so it costs nothing.
     */
    public int penalty() {
        int n = fouls(Rule.G410) + Math.max(fouls(Rule.G421), pinMajors);
        for (Rule r : RULES) {
            if (warnsFirst(r) && r != Rule.G408 && r != Rule.G409 && fouls(r) > 1) {
                n++;
            }
        }
        return MAJOR * n;
    }

    /** A YELLOW CARD is likely: a rule that warns first was broken again. */
    public boolean yellowCard() {
        for (Rule r : RULES) {
            if (warnsFirst(r) && fouls(r) > 1) {
                return true;
            }
        }
        return false;
    }

    private static boolean warnsFirst(Rule r) {
        return r != Rule.G405 && r != Rule.G410 && r != Rule.G421;
    }

    /** Episodes of a rule so far. */
    public int fouls(Rule rule) {
        return episodes[rule.ordinal()];
    }

    /** First time a rule was flagged (ns), or {@link Long#MIN_VALUE}. */
    public long firstNs(Rule rule) {
        return firstNs[rule.ordinal()];
    }

    /** True when the robot's footprint touches a leg of the one frame that holds both HIVEs. */
    public static boolean onHiveLeg(RobotTruth r) {
        double c = StrictMath.cos(r.headingRad());
        double s = StrictMath.sin(r.headingRad());
        double half = IntakeCapture.HALF_LENGTH_M;
        double leg = FieldConfig.HIVE_LEG_SIZE_M;
        double hx = FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 - leg / 2.0;
        double hy = FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 - leg / 2.0;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) {
                double dx = SimTruth.fieldX(sx * hx, sy * hy) - r.xM();
                double dy = SimTruth.fieldY(sx * hx, sy * hy) - r.yM();
                double fx = c * dx + s * dy;
                double fy = -s * dx + c * dy;
                if (Math.abs(fx) <= half + leg / 2.0 && Math.abs(fy) <= half + leg / 2.0) {
                    return true;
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
        // a footprint corner inside the zone, or the zone's nearest point inside the footprint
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
