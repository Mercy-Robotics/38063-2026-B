package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The match-rule checks (ARCHITECTURE.md 21 and the "Rule stops" of section 10; M5-PLAN.md G6 and 4.1; Competition
 * Manual TU13 section 11). One home per rule: {@code ShotRules} keeps the arc checks and reads {@link #AUTO_LAST_GATE_S} and
 * {@link #END_STOP_MARGIN_S} from here. Each check answers for one loop from {@link In}:
 * <ul>
 *   <li><b>G402</b> (AUTO): the robot's footprint, predicted {@link #G402_LOOKAHEAD_S} ahead, stays on our half with
 *       the {@link #G402_MARGIN_M} margin (center line x = S/2; red half x &lt; S/2).</li>
 *   <li><b>G403</b>: no powered motion in the transition: no new gate turn in AUTO's last {@link #AUTO_LAST_GATE_S},
 *       and every output stopped once AUTO is over.</li>
 *   <li><b>G404</b>: everything at rest by 0:00: no new gate turn in TeleOp's last {@link #END_STOP_MARGIN_S}, and
 *       every output stopped once TeleOp is over.</li>
 *   <li><b>G407</b>: never CONTROL more than {@link #MAX_CONTROL} balls, the FLOWER stack counted through contact
 *       (CONTROL is transitive, Glossary): collecting is refused at 4 held; touching a FLOWER is refused when the held
 *       count plus the stack being touched would pass 4.</li>
 *   <li><b>G408</b>: an opponent NECTAR is never kept: REJECT.</li>
 *   <li><b>G409</b>: while our HIVE is in its fall window, no shot, and the intake is off near the HIVE.</li>
 *   <li><b>G410</b>: no NECTAR into a FLOWER before 1:00 of TeleOp is left (plus the unlock margin).</li>
 *   <li><b>G417</b>: our own up CELL only ({@code ShotRules.ownCell}).</li>
 *   <li><b>G418</b>: FLOWER removal only of POLLEN, only out of the bottom: no pull with NECTAR seen on the FLOWER.</li>
 * </ul>
 * Time left counts from the first RUNNING loop with the game-manual period lengths ({@link MatchClock}). The rules
 * apply in AUTO and TeleOp only. Pure Java; allocation-free.
 */
public final class RuleGuards {
    /** G403: AUTO's last gate turn starts by 29.4 s of 30 (AUTO-PLANNER.md 12.2) [VERIFY: the START lag]. */
    public static final double AUTO_LAST_GATE_S = 0.6;
    /** G404: TeleOp's end stop margin, everything still by 0:00 (AUTO-PLANNER.md 12.3) [VERIFY: the START lag]. */
    public static final double END_STOP_MARGIN_S = 0.3;
    /** G410: the FLOWERs unlock with 1:00 of TeleOp left (Competition Manual TU13 G410). */
    public static final double FLOWER_UNLOCK_LEFT_S = 60.0;
    /** G407: never CONTROL more than 4 balls (Competition Manual TU13 G407). */
    public static final int MAX_CONTROL = 4;
    /** G402: the team margin from the center line (AUTO-PLANNER.md 7: 0.5 in). */
    public static final double G402_MARGIN_M = 0.5 * 0.0254;
    /** G402: the footprint is checked this far ahead (KINETIC-PLAN.md 16.5) [est]. */
    public static final double G402_LOOKAHEAD_S = 0.3;
    /** The center line x = S/2 (Competition Manual TU13 field; {@code FieldConfig}). */
    public static final double CENTER_X_M = FieldConfig.FIELD_SIZE_M / 2.0;

    /** The match facts this loop. */
    public static final class In {
        public double tS;
        public boolean auto;
        public boolean teleop;
        public boolean running;
        public boolean stopped;
        public Alliance alliance = Alliance.RED;
        public boolean poseValid;
        public double xM;
        public double yM;
        public double headingRad;
        public double vxMps;
        public double vyMps;
        /** Balls held (the count's limit view: UNKNOWN counts as 4). */
        public int held;
        /** Balls in the FLOWER stack the robot touches or would touch (transitive CONTROL). */
        public int flowerStack;
        public boolean opponentNectarAboard;
        /** Our HIVE is in its fall window. */
        public boolean hiveFalling;
        public boolean nearHive;
        /** NECTAR seen on the FLOWER column (the webcam). */
        public boolean flowerNectarSeen;
    }

    private final double autoLenS = MatchClock.auto().left(0.0);
    private final double teleLenS = MatchClock.teleop().left(0.0);
    private boolean runningSeen;
    private double runningStartS;
    private double timeLeftS;
    private boolean noGateTurn;
    private boolean stopAll;
    private boolean g403;
    private boolean g404;
    private boolean g402;
    private boolean flowerUnlocked;
    private boolean noShot;
    private boolean intakeOff;
    private double flowerUnlockMarginS = 1.0;

    /** {@code Shot.FLOWER_UNLOCK_MARGIN_S} (the robot clock's lag) from the superstructure's tunables. */
    public void setFlowerUnlockMarginS(double s) {
        flowerUnlockMarginS = s;
    }

    /** Step 9: every rule for this loop. */
    public void update(In in) {
        boolean ruled = in.auto || in.teleop;
        if (in.running) {
            if (!runningSeen) {
                runningSeen = true;
                runningStartS = in.tS;
            }
        } else if (!in.stopped) {
            runningSeen = false;
        }
        double len = in.auto ? autoLenS : teleLenS;
        timeLeftS = !runningSeen ? len : Math.max(0.0, len - Math.max(0.0, in.tS - runningStartS));
        boolean over = in.stopped || (runningSeen && timeLeftS <= 0.0);
        g403 = ruled && in.auto && (over || (in.running && timeLeftS <= AUTO_LAST_GATE_S));
        g404 = ruled && in.teleop && (over || (in.running && timeLeftS <= END_STOP_MARGIN_S));
        noGateTurn = g403 || g404;
        stopAll = ruled && over;
        g402 = ruled && in.auto && in.running && in.poseValid && crossesCenter(in);
        flowerUnlocked = in.teleop && in.running && timeLeftS <= FLOWER_UNLOCK_LEFT_S - flowerUnlockMarginS;
        noShot = in.hiveFalling;
        intakeOff = in.hiveFalling && in.nearHive;
    }

    /** G402: any footprint corner, predicted ahead, within the margin of (or past) the center line. */
    public static boolean crossesCenter(In in) {
        double x = in.xM + in.vxMps * G402_LOOKAHEAD_S;
        double y = in.yM + in.vyMps * G402_LOOKAHEAD_S;
        double c = StrictMath.cos(in.headingRad);
        double s = StrictMath.sin(in.headingRad);
        double maxX = Double.NEGATIVE_INFINITY;
        double minX = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) {
            double fx = i < 2 ? QbConfig.Size.EXTENT_FRONT_M : -QbConfig.Size.EXTENT_REAR_M;
            double fy = (i & 1) == 0 ? QbConfig.Size.EXTENT_LEFT_M : -QbConfig.Size.EXTENT_RIGHT_M;
            double wx = x + c * fx - s * fy;
            maxX = Math.max(maxX, wx);
            minX = Math.min(minX, wx);
        }
        return in.alliance == Alliance.RED ? maxX > CENTER_X_M - G402_MARGIN_M : minX < CENTER_X_M + G402_MARGIN_M;
    }

    /** G407: collecting is refused at 4 held. */
    public static boolean collectAllowed(int held) {
        return held < MAX_CONTROL;
    }

    /** G407 with transitive CONTROL: touching a FLOWER whose stack would put the total over 4 is refused. */
    public static boolean flowerTouchAllowed(int held, int stack) {
        return held >= 0 && stack >= 0 && held + stack <= MAX_CONTROL;
    }

    /** G408: an opponent NECTAR aboard is rejected. */
    public static boolean mustReject(In in) {
        return in.opponentNectarAboard;
    }

    /** G418: a FLOWER pull only removes POLLEN out of the bottom: refused with NECTAR seen on the column. */
    public static boolean flowerPullAllowed(In in) {
        return !in.flowerNectarSeen;
    }

    /** G410: NECTAR may enter a FLOWER. */
    public boolean flowerUnlocked() {
        return flowerUnlocked;
    }

    public double timeLeftS() {
        return timeLeftS;
    }

    /** G403 or G404: no new gate turn. */
    public boolean noGateTurn() {
        return noGateTurn;
    }

    /** The period is over (G403 in AUTO, G404 in TeleOp): every output stops. */
    public boolean stopAll() {
        return stopAll;
    }

    public boolean g403() {
        return g403;
    }

    public boolean g404() {
        return g404;
    }

    /** G402: the predicted footprint crosses into the other half (AUTO). */
    public boolean g402() {
        return g402;
    }

    /** G409: no shot this loop. */
    public boolean noShot() {
        return noShot;
    }

    /** G409: the intake is off this loop. */
    public boolean intakeOff() {
        return intakeOff;
    }
}
