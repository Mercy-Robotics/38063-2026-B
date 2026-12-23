package org.firstinspires.ftc.teamcode.game;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The match-rule checks of Competition Manual TU13 section 11, once a loop from {@link In}. Time left counts from the
 * first RUNNING loop. The rules apply in AUTO and TeleOp only.
 */
public final class RuleGuards {
    /** G403: no new gate turn this close to the end of AUTO. VERIFY the START lag. */
    public static final double AUTO_LAST_GATE_S = 0.6;
    /** G404: everything still by 0:00. VERIFY the START lag. */
    public static final double END_STOP_MARGIN_S = 0.3;
    /** G410: the FLOWERs unlock with this much TeleOp left. */
    public static final double FLOWER_UNLOCK_LEFT_S = 60.0;
    /** G407: never CONTROL more than 4 balls. */
    public static final int MAX_CONTROL = 4;
    /** G402: the team margin from the center line. */
    public static final double G402_MARGIN_M = 0.5 * 0.0254;
    /** G402: the footprint is checked this far ahead (est). */
    public static final double G402_LOOKAHEAD_S = 0.3;
    public static final double CENTER_X_M = FieldConfig.FIELD_SIZE_M / 2.0;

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
        /** The count's limit view: unknown counts as 4. */
        public int held;
        /** Balls in the FLOWER stack the robot touches (CONTROL is transitive). */
        public int flowerStack;
        public boolean hiveFalling;
        public boolean nearHive;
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

    /** The robot clock's lag. */
    public void setFlowerUnlockMarginS(double s) {
        flowerUnlockMarginS = s;
    }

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

    /** G402: a footprint corner, predicted ahead, is within the margin of (or past) the center line. */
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

    /** G407: CONTROL is transitive, so a touched FLOWER stack counts. */
    public static boolean flowerTouchAllowed(int held, int stack) {
        return held >= 0 && stack >= 0 && held + stack <= MAX_CONTROL;
    }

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

    public boolean stopAll() {
        return stopAll;
    }

    public boolean g403() {
        return g403;
    }

    public boolean g404() {
        return g404;
    }

    /** G402 (AUTO): the predicted footprint crosses into the other half. */
    public boolean g402() {
        return g402;
    }

    public boolean noShot() {
        return noShot;
    }

    public boolean intakeOff() {
        return intakeOff;
    }
}
