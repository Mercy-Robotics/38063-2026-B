package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.game.BallQueue;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.nav.SpillKeepOut;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * Everything a plan reads, copied at post time into fixed arrays; the worker reads only its own copy.
 * <b>Always RED:</b> set {@link #blue} before {@link #fill} and a BLUE world is turned half a turn as it is copied. The
 * director sets the fields the world does not know after the fill. No allocation.
 */
public final class WorldSnapshot {
    public static final int MAX_BALLS = WorldView.MAX_BALLS;
    public static final int MAX_ROBOTS = WorldView.MAX_ROBOTS;
    /** Seen single balls the menu considers at most. */
    public static final int MAX_SEEN = 6;
    /** {@link BallKind} order. */
    public static final int KIND_POLLEN = 0;
    public static final int KIND_NECTAR_RED = 1;
    public static final int KIND_NECTAR_BLUE = 2;

    public long seq;
    public Horizon horizon = Horizon.AUTO;
    /** AUTO or TeleOp elapsed (s). */
    public double tS;
    /** Our alliance is BLUE; set before {@link #fill}. */
    public boolean blue;

    public double xM;
    public double yM;
    public double headingRad;
    public double vxMps;
    public double vyMps;
    public boolean poseTrusted;

    /** The G407 count (UNKNOWN acts as 4). */
    public int heldCount;
    /** The planner counts unknown as POLLEN. */
    public int heldPollen;
    public int heldNectar;
    public int heldUnknown;

    public boolean ourUpIsAudience;
    public final double[] fillPmf = new double[WorldView.FILL_BINS];
    public boolean midTip;
    /** TeleOp: where our spill is about to fall (G409), or null. */
    public SpillKeepOut spill;
    /** Our count has the up CELL full: it tips as soon as the last balls land. */
    public boolean tipDue;
    public int ballCount;
    /** Age of the newest webcam frame (s). */
    public double frameAgeS = Double.POSITIVE_INFINITY;
    public final double[] ballX = new double[MAX_BALLS];
    public final double[] ballY = new double[MAX_BALLS];
    public final int[] ballKind = new int[MAX_BALLS];
    public final double[] ballConf = new double[MAX_BALLS];
    public final int[] ballSource = new int[MAX_BALLS];
    public int robotCount;
    public final double[] robotX = new double[MAX_ROBOTS];
    public final double[] robotY = new double[MAX_ROBOTS];
    public final double[] robotVx = new double[MAX_ROBOTS];
    public final double[] robotVy = new double[MAX_ROBOTS];
    public final double[] robotR = new double[MAX_ROBOTS];
    public final int[] robotKind = new int[MAX_ROBOTS];
    public final double[] robotStationaryS = new double[MAX_ROBOTS];

    public final int[] flowerState = new int[WorldView.FLOWERS];
    public final double[] flowerPollen = new double[WorldView.FLOWERS];

    public int partnerPreset;

    /** The director sets these after the fill. */
    public int pullsDone;
    /** Off the start position (LEAVE). */
    public boolean leftStart;
    public boolean parked;
    /** Swept already; the world may still hold stale priors. */
    public boolean dropRowTaken;
    public boolean gardenTaken;
    /** The running task's kind ordinal and target (-1: none). */
    public int commitKind = -1;
    public int commitTarget = -1;
    /** The flywheel is up to speed. */
    public boolean spun;
    public boolean shooterOk = true;
    public boolean intakeOk = true;
    public boolean flowerToolOk = true;
    /** TeleOp: when the forced park takes over (s TeleOp elapsed; NaN: unknown). */
    public double forcedParkS = Double.NaN;

    /** Expected balls per source, derived by {@link #summarize}. */
    public double gardenExp;
    public double partnerDropExp;
    public double partnerDropX;
    public double partnerDropY;
    /** The audience-wall row on our half. */
    public double wallRowExp;
    public double wallRowXMin;
    public double wallRowXMax;
    public double wallRowNectar;
    /** Own NECTAR. */
    public double loadingZoneExp;
    /** Seen balls outside every source row. */
    public int seenCount;
    public final double[] seenX = new double[MAX_SEEN];
    public final double[] seenY = new double[MAX_SEEN];
    public final int[] seenKind = new int[MAX_SEEN];
    public void fill(WorldView w, RobotState s, double tS, Horizon h, long seq) {
        this.seq = seq;
        this.horizon = h;
        this.tS = tS;
        xM = mx(s.xM, s.yM);
        yM = my(s.xM, s.yM);
        headingRad = blue ? FieldFrames.wrapRad(s.headingRad + StrictMath.PI) : s.headingRad;
        vxMps = blue ? -s.vxMPerS : s.vxMPerS;
        vyMps = blue ? -s.vyMPerS : s.vyMPerS;
        poseTrusted = s.poseTrusted;
        heldCount = s.sup.limitCount();
        fillHeld(s.sup.queue);
        ourUpIsAudience = w.ourUpIsAudience();
        for (int i = 0; i < WorldView.FILL_BINS; i++) {
            fillPmf[i] = w.fillPmf(i);
        }
        midTip = w.midTip();
        frameAgeS = w.frameAgeS();
        tipDue = s.shot.nextCell;
        int nb = Math.min(w.ballCount(), MAX_BALLS);
        ballCount = nb;
        for (int i = 0; i < nb; i++) {
            double bx = w.ballXM(i);
            double by = w.ballYM(i);
            ballX[i] = mx(bx, by);
            ballY[i] = my(bx, by);
            ballKind[i] = ownKind(w.ballKind(i));
            ballConf[i] = w.ballConf(i);
            ballSource[i] = w.ballSource(i);
        }
        int nr = Math.min(w.robotCount(), MAX_ROBOTS);
        robotCount = nr;
        for (int i = 0; i < nr; i++) {
            double rx = w.robotXM(i);
            double ry = w.robotYM(i);
            robotX[i] = mx(rx, ry);
            robotY[i] = my(rx, ry);
            robotVx[i] = blue ? -w.robotVxMps(i) : w.robotVxMps(i);
            robotVy[i] = blue ? -w.robotVyMps(i) : w.robotVyMps(i);
            robotR[i] = w.robotRadiusM(i);
            robotKind[i] = w.robotKind(i).ordinal();
            robotStationaryS[i] = w.robotStationaryS(i);
        }
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            flowerState[f] = w.flowerState(f).ordinal();
            flowerPollen[f] = w.flowerPollenMean(f);
        }
partnerPreset = w.partnerPreset().ordinal();
        summarize();
    }

    /** NECTAR kinds as seen from RED: ours is always NECTAR_RED in the copy. */
    private int ownKind(BallKind k) {
        if (!blue || k == BallKind.POLLEN || k == BallKind.UNKNOWN) {
            return k.ordinal();
        }
        return k == BallKind.NECTAR_BLUE ? KIND_NECTAR_RED : KIND_NECTAR_BLUE;
    }

    private double mx(double x, double y) {
        return blue ? FieldFrames.SIZE_M - x : x;
    }

    private double my(double x, double y) {
        return blue ? FieldFrames.SIZE_M - y : y;
    }

    /** The held kinds from the queue; the count never drops below the queue. */
    public void fillHeld(BallQueue q) {
        heldPollen = 0;
        heldNectar = 0;
        heldUnknown = 0;
        int n = q.size();
        for (int i = 0; i < n; i++) {
            BallType t = q.type(i);
            if (t == BallType.POLLEN) {
                heldPollen++;
            } else if (t == BallType.OWN_NECTAR) {
                heldNectar++;
            } else {
                heldUnknown++;
            }
        }
        int extra = heldCount - n;
        if (extra > 0) {
            heldUnknown += extra;
        }
    }

    /** Derives the source sums and the seen singles from the ball arrays; {@link #fill} calls it. */
    public void summarize() {
        gardenExp = 0.0;
        partnerDropExp = 0.0;
        double pdx = 0.0;
        double pdy = 0.0;
        wallRowExp = 0.0;
        wallRowNectar = 0.0;
        wallRowXMin = Double.NaN;
        wallRowXMax = Double.NaN;
        loadingZoneExp = 0.0;
        seenCount = 0;
        for (int i = 0; i < ballCount; i++) {
            int k = ballKind[i];
            if (k == KIND_NECTAR_BLUE) {
                continue; // never theirs (G408)
            }
            double c = ballConf[i];
            int src = ballSource[i];
            double x = ballX[i];
            double y = ballY[i];
            if (src == WorldView.SOURCE_PRIOR_GARDEN || src == WorldView.SOURCE_SEEN && inGarden(x, y)) {
                gardenExp += c;
            } else if (src == WorldView.SOURCE_PRIOR_PARTNER_DROP || src == WorldView.SOURCE_SEEN && inDropRow(x, y)) {
                partnerDropExp += c;
                pdx += c * x;
                pdy += c * y;
            } else if (src == WorldView.SOURCE_PRIOR_LOADING_ZONE) {
                loadingZoneExp += c;
            } else if (src == WorldView.SOURCE_PRIOR_WALL_ROW
                    || (src == WorldView.SOURCE_PRIOR_SPILL || src == WorldView.SOURCE_SEEN) && onAudienceWall(x, y)) {
                wallRowExp += c;
                if (k == KIND_NECTAR_RED) {
                    wallRowNectar += c;
                }
                wallRowXMin = Double.isNaN(wallRowXMin) ? x : Math.min(wallRowXMin, x);
                wallRowXMax = Double.isNaN(wallRowXMax) ? x : Math.max(wallRowXMax, x);
            } else if (seenCount < MAX_SEEN && x <= PlanField.HALF_M) {
                seenX[seenCount] = x;
                seenY[seenCount] = y;
                seenKind[seenCount] = k;
                seenCount++;
            }
        }
        if (partnerDropExp > 1e-9) {
            partnerDropX = pdx / partnerDropExp;
            partnerDropY = pdy / partnerDropExp;
        } else {
            partnerDropX = Double.NaN;
            partnerDropY = Double.NaN;
        }
    }

    /** In the row the P6 partner staged: along its side, near the red wall. */
    private boolean inDropRow(double x, double y) {
        return PartnerModel.hasDropRow(partnerPreset) && x < 0.5 && Math.abs(y - PlannerConfig.P6_ROW_Y_M) < 0.1;
    }

    /** Inside our GARDEN strip (with a ball's reach). */
    public static boolean inGarden(double x, double y) {
        return x <= PlanField.GARDEN_START_X - PlanField.HALF_DIAG_M + 0.05 && y <= 0.12;
    }

    /** Along the audience wall on our half, centerward of the GARDEN. */
    public static boolean onAudienceWall(double x, double y) {
        return y <= 0.12 && x > PlanField.GARDEN_START_X - PlanField.HALF_DIAG_M + 0.05
                && x <= PlanField.CENTER_X_LIMIT_M;
    }

    public int heldPollenEq() {
        return heldPollen + heldUnknown;
    }

    public void copyFrom(WorldSnapshot o) {
        seq = o.seq;
        horizon = o.horizon;
        tS = o.tS;
        blue = o.blue;
        xM = o.xM;
        yM = o.yM;
        headingRad = o.headingRad;
        vxMps = o.vxMps;
        vyMps = o.vyMps;
        poseTrusted = o.poseTrusted;
        heldCount = o.heldCount;
        heldPollen = o.heldPollen;
        heldNectar = o.heldNectar;
        heldUnknown = o.heldUnknown;
        ourUpIsAudience = o.ourUpIsAudience;
        System.arraycopy(o.fillPmf, 0, fillPmf, 0, fillPmf.length);
        midTip = o.midTip;
        tipDue = o.tipDue;
        ballCount = o.ballCount;
        frameAgeS = o.frameAgeS;
        System.arraycopy(o.ballX, 0, ballX, 0, MAX_BALLS);
        System.arraycopy(o.ballY, 0, ballY, 0, MAX_BALLS);
        System.arraycopy(o.ballKind, 0, ballKind, 0, MAX_BALLS);
        System.arraycopy(o.ballConf, 0, ballConf, 0, MAX_BALLS);
        System.arraycopy(o.ballSource, 0, ballSource, 0, MAX_BALLS);
        robotCount = o.robotCount;
        System.arraycopy(o.robotX, 0, robotX, 0, MAX_ROBOTS);
        System.arraycopy(o.robotY, 0, robotY, 0, MAX_ROBOTS);
        System.arraycopy(o.robotVx, 0, robotVx, 0, MAX_ROBOTS);
        System.arraycopy(o.robotVy, 0, robotVy, 0, MAX_ROBOTS);
        System.arraycopy(o.robotR, 0, robotR, 0, MAX_ROBOTS);
        System.arraycopy(o.robotKind, 0, robotKind, 0, MAX_ROBOTS);
        System.arraycopy(o.robotStationaryS, 0, robotStationaryS, 0, MAX_ROBOTS);
        System.arraycopy(o.flowerState, 0, flowerState, 0, flowerState.length);
        System.arraycopy(o.flowerPollen, 0, flowerPollen, 0, flowerPollen.length);
        partnerPreset = o.partnerPreset;
        pullsDone = o.pullsDone;
        leftStart = o.leftStart;
        parked = o.parked;
        dropRowTaken = o.dropRowTaken;
        gardenTaken = o.gardenTaken;
        commitKind = o.commitKind;
        commitTarget = o.commitTarget;
        spun = o.spun;
        shooterOk = o.shooterOk;
        intakeOk = o.intakeOk;
        flowerToolOk = o.flowerToolOk;
        forcedParkS = o.forcedParkS;
        gardenExp = o.gardenExp;
        partnerDropExp = o.partnerDropExp;
        partnerDropX = o.partnerDropX;
        partnerDropY = o.partnerDropY;
        wallRowExp = o.wallRowExp;
        wallRowXMin = o.wallRowXMin;
        wallRowXMax = o.wallRowXMax;
        wallRowNectar = o.wallRowNectar;
        loadingZoneExp = o.loadingZoneExp;
        seenCount = o.seenCount;
        System.arraycopy(o.seenX, 0, seenX, 0, MAX_SEEN);
        System.arraycopy(o.seenY, 0, seenY, 0, MAX_SEEN);
        System.arraycopy(o.seenKind, 0, seenKind, 0, MAX_SEEN);
    }

    /** The AUTO start: nothing seen, the starting CELL (5 eq) up on the audience side, every FLOWER full. */
    public void clearToStart() {
        seq = 0;
        horizon = Horizon.AUTO;
        tS = 0.0;
        blue = false;
        xM = PlanField.START_X;
        yM = PlanField.START_Y;
        headingRad = PlanField.START_H;
        vxMps = 0.0;
        vyMps = 0.0;
        poseTrusted = true;
        heldCount = 4;
        heldPollen = 4;
        heldNectar = 0;
        heldUnknown = 0;
        ourUpIsAudience = true;
        VolleyModel.delta(fillPmf, 15);
        midTip = false;
        tipDue = false;
        ballCount = 0;
        robotCount = 0;
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            flowerState[f] = 0;
            flowerPollen[f] = 4.0;
        }
        partnerPreset = 0;
        pullsDone = 0;
        leftStart = false;
        parked = false;
        dropRowTaken = false;
        gardenTaken = false;
        commitKind = -1;
        commitTarget = -1;
        spun = false;
        shooterOk = true;
        intakeOk = true;
flowerToolOk = true;
        forcedParkS = Double.NaN;
        summarize();
    }

    /** Adds a RED-frame ball (tests and the sim); false when full. */
    public boolean addBall(double x, double y, int kind, double conf, int source) {
        if (ballCount >= MAX_BALLS) {
            return false;
        }
        ballX[ballCount] = x;
        ballY[ballCount] = y;
        ballKind[ballCount] = kind;
        ballConf[ballCount] = conf;
        ballSource[ballCount] = source;
        ballCount++;
        return true;
    }
}
