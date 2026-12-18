package org.firstinspires.ftc.teamcode.auto.plan;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * Everything a plan reads, copied at post time (AUTO-PLANNER.md 4.1; AUTONOMY.md 6). A flat object of primitives and
 * fixed arrays; the worker reads only its own copy. The {@link #fill} and {@link #copyFrom} signatures are the contract
 * the autonomy uses; lane A owns the fields and adds the rest of AUTO-PLANNER.md 4.1 (held queue order, sources,
 * partner lanes, health, history). Zero allocation.
 */
public final class WorldSnapshot {
    public static final int MAX_BALLS = WorldView.MAX_BALLS;
    public static final int MAX_ROBOTS = WorldView.MAX_ROBOTS;

    public long seq;
    public long worldVersion;
    public Horizon horizon = Horizon.AUTO;
    /** Match time (s, AUTO or TeleOp elapsed). */
    public double tS;

    public double xM;
    public double yM;
    public double headingRad;
    public double vxMps;
    public double vyMps;
    public double omegaRadPerS;
    public boolean poseTrusted;

    /** G407 count (UNKNOWN acts as 4). */
    public int heldCount;

    public boolean ourUpIsAudience;
    public final double[] fillPmf = new double[WorldView.FILL_BINS];
    public boolean midTip;

    public int ballCount;
    public final double[] ballX = new double[MAX_BALLS];
    public final double[] ballY = new double[MAX_BALLS];
    public final int[] ballKind = new int[MAX_BALLS];
    public final double[] ballConf = new double[MAX_BALLS];
    public final int[] ballSource = new int[MAX_BALLS];
    public final int[] ballGroup = new int[MAX_BALLS];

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

    /** Fills this snapshot from the world view and the loop state at match time {@code tS}. Main thread; no allocation. */
    public void fill(WorldView w, RobotState s, double tS, Horizon h, long seq) {
        this.seq = seq;
        this.worldVersion = w.worldVersion();
        this.horizon = h;
        this.tS = tS;
        xM = s.xM;
        yM = s.yM;
        headingRad = s.headingRad;
        vxMps = s.vxMPerS;
        vyMps = s.vyMPerS;
        omegaRadPerS = s.omegaRadPerS;
        poseTrusted = s.poseTrusted;
        heldCount = s.sup.limitCount();
        ourUpIsAudience = w.ourUpIsAudience();
        for (int i = 0; i < WorldView.FILL_BINS; i++) {
            fillPmf[i] = w.fillPmf(i);
        }
        midTip = w.midTip();
        int nb = Math.min(w.ballCount(), MAX_BALLS);
        ballCount = nb;
        for (int i = 0; i < nb; i++) {
            ballX[i] = w.ballXM(i);
            ballY[i] = w.ballYM(i);
            ballKind[i] = w.ballKind(i).ordinal();
            ballConf[i] = w.ballConf(i);
            ballSource[i] = w.ballSource(i);
            ballGroup[i] = w.ballGroup(i);
        }
        int nr = Math.min(w.robotCount(), MAX_ROBOTS);
        robotCount = nr;
        for (int i = 0; i < nr; i++) {
            robotX[i] = w.robotXM(i);
            robotY[i] = w.robotYM(i);
            robotVx[i] = w.robotVxMps(i);
            robotVy[i] = w.robotVyMps(i);
            robotR[i] = w.robotRadiusM(i);
            robotKind[i] = w.robotKind(i).ordinal();
            robotStationaryS[i] = w.robotStationaryS(i);
        }
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            flowerState[f] = w.flowerState(f).ordinal();
            flowerPollen[f] = w.flowerPollenMean(f);
        }
        partnerPreset = w.partnerPreset().ordinal();
    }

    /** Copies every field of {@code o} (the worker's private copy). No allocation. */
    public void copyFrom(WorldSnapshot o) {
        seq = o.seq;
        worldVersion = o.worldVersion;
        horizon = o.horizon;
        tS = o.tS;
        xM = o.xM;
        yM = o.yM;
        headingRad = o.headingRad;
        vxMps = o.vxMps;
        vyMps = o.vyMps;
        omegaRadPerS = o.omegaRadPerS;
        poseTrusted = o.poseTrusted;
        heldCount = o.heldCount;
        ourUpIsAudience = o.ourUpIsAudience;
        System.arraycopy(o.fillPmf, 0, fillPmf, 0, fillPmf.length);
        midTip = o.midTip;
        ballCount = o.ballCount;
        System.arraycopy(o.ballX, 0, ballX, 0, MAX_BALLS);
        System.arraycopy(o.ballY, 0, ballY, 0, MAX_BALLS);
        System.arraycopy(o.ballKind, 0, ballKind, 0, MAX_BALLS);
        System.arraycopy(o.ballConf, 0, ballConf, 0, MAX_BALLS);
        System.arraycopy(o.ballSource, 0, ballSource, 0, MAX_BALLS);
        System.arraycopy(o.ballGroup, 0, ballGroup, 0, MAX_BALLS);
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
    }
}
