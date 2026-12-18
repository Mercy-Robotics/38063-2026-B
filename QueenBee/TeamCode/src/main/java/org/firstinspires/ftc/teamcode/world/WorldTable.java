package org.firstinspires.ftc.teamcode.world;

/**
 * A plain, settable {@link WorldView}: preallocated arrays and scalars with public fields (AUTONOMY.md 4). The world
 * model writes its output here; tests and the other lanes build worlds by hand with it. No logic beyond bounds and
 * {@link #clear}. Contract file: only the integrator changes it.
 */
public final class WorldTable implements WorldView {
    public int ballCount;
    public final double[] ballX = new double[MAX_BALLS];
    public final double[] ballY = new double[MAX_BALLS];
    public final BallKind[] ballKind = new BallKind[MAX_BALLS];
    public final double[] ballConf = new double[MAX_BALLS];
    public final double[] ballSigma = new double[MAX_BALLS];
    public final int[] ballSource = new int[MAX_BALLS];
    public final int[] ballGroup = new int[MAX_BALLS];
    public final int[] ballGroupShape = new int[MAX_BALLS];
    public final double[] ballLastSeenS = new double[MAX_BALLS];

    public int robotCount;
    public final double[] robotX = new double[MAX_ROBOTS];
    public final double[] robotY = new double[MAX_ROBOTS];
    public final double[] robotVx = new double[MAX_ROBOTS];
    public final double[] robotVy = new double[MAX_ROBOTS];
    public final double[] robotRadius = new double[MAX_ROBOTS];
    public final double[] robotSigma = new double[MAX_ROBOTS];
    public final TrackKind[] robotKind = new TrackKind[MAX_ROBOTS];
    public final double[] robotConf = new double[MAX_ROBOTS];
    public final double[] robotStationaryS = new double[MAX_ROBOTS];

    /** Row-major, {@code [iy * GRID_N + ix]}, 0 to 1. */
    public final double[] grid = new double[GRID_N * GRID_N];

    public boolean ourUpIsAudience = true;
    public final double[] fillPmf = new double[FILL_BINS];
    public boolean midTip;
    public long allianceTips;

    public final FlowerState[] flowerState = new FlowerState[FLOWERS];
    public final double[] flowerPollenMean = new double[FLOWERS];
    public final boolean[] flowerFresh = new boolean[FLOWERS];
    public final double[] flowerLastCheckS = new double[FLOWERS];

    public PartnerPreset partnerPreset = PartnerPreset.P0_UNKNOWN;
    public long worldVersion;
    public double frameAgeS = Double.POSITIVE_INFINITY;

    public WorldTable() {
        clear();
    }

    /**
     * The start of a match: no balls or robots, an empty grid, our up CELL holding the 3 staged NECTAR (5
     * POLLEN-equivalents, bin 15), every FLOWER FULL with 4 POLLEN, partner P0.
     */
    public void clear() {
        ballCount = 0;
        for (int i = 0; i < MAX_BALLS; i++) {
            ballX[i] = 0.0;
            ballY[i] = 0.0;
            ballKind[i] = BallKind.UNKNOWN;
            ballConf[i] = 0.0;
            ballSigma[i] = 0.0;
            ballSource[i] = SOURCE_SEEN;
            ballGroup[i] = -1;
            ballGroupShape[i] = GROUP_SINGLE;
            ballLastSeenS[i] = 0.0;
        }
        robotCount = 0;
        for (int i = 0; i < MAX_ROBOTS; i++) {
            robotX[i] = 0.0;
            robotY[i] = 0.0;
            robotVx[i] = 0.0;
            robotVy[i] = 0.0;
            robotRadius[i] = 0.0;
            robotSigma[i] = 0.0;
            robotKind[i] = TrackKind.UNKNOWN;
            robotConf[i] = 0.0;
            robotStationaryS[i] = 0.0;
        }
        for (int i = 0; i < grid.length; i++) {
            grid[i] = 0.0;
        }
        ourUpIsAudience = true;
        for (int i = 0; i < FILL_BINS; i++) {
            fillPmf[i] = 0.0;
        }
        fillPmf[15] = 1.0;
        midTip = false;
        allianceTips = 0;
        for (int f = 0; f < FLOWERS; f++) {
            flowerState[f] = FlowerState.FULL;
            flowerPollenMean[f] = 4.0;
            flowerFresh[f] = false;
            flowerLastCheckS[f] = 0.0;
        }
        partnerPreset = PartnerPreset.P0_UNKNOWN;
        worldVersion = 0;
        frameAgeS = Double.POSITIVE_INFINITY;
    }

    @Override
    public int ballCount() {
        return ballCount;
    }

    @Override
    public double ballXM(int i) {
        return ballX[i];
    }

    @Override
    public double ballYM(int i) {
        return ballY[i];
    }

    @Override
    public BallKind ballKind(int i) {
        return ballKind[i];
    }

    @Override
    public double ballConf(int i) {
        return ballConf[i];
    }

    @Override
    public double ballSigmaM(int i) {
        return ballSigma[i];
    }

    @Override
    public int ballSource(int i) {
        return ballSource[i];
    }

    @Override
    public int ballGroup(int i) {
        return ballGroup[i];
    }

    @Override
    public int ballGroupShape(int i) {
        return ballGroupShape[i];
    }

    @Override
    public double ballLastSeenS(int i) {
        return ballLastSeenS[i];
    }

    @Override
    public int robotCount() {
        return robotCount;
    }

    @Override
    public double robotXM(int i) {
        return robotX[i];
    }

    @Override
    public double robotYM(int i) {
        return robotY[i];
    }

    @Override
    public double robotVxMps(int i) {
        return robotVx[i];
    }

    @Override
    public double robotVyMps(int i) {
        return robotVy[i];
    }

    @Override
    public double robotRadiusM(int i) {
        return robotRadius[i];
    }

    @Override
    public double robotSigmaM(int i) {
        return robotSigma[i];
    }

    @Override
    public TrackKind robotKind(int i) {
        return robotKind[i];
    }

    @Override
    public double robotConf(int i) {
        return robotConf[i];
    }

    @Override
    public double robotStationaryS(int i) {
        return robotStationaryS[i];
    }

    @Override
    public double occupancy(int ix, int iy) {
        if (ix < 0 || iy < 0 || ix >= GRID_N || iy >= GRID_N) {
            return 0.0;
        }
        return grid[iy * GRID_N + ix];
    }

    @Override
    public boolean ourUpIsAudience() {
        return ourUpIsAudience;
    }

    @Override
    public double fillPmf(int bin) {
        return fillPmf[bin];
    }

    @Override
    public boolean midTip() {
        return midTip;
    }

    @Override
    public long allianceTips() {
        return allianceTips;
    }

    @Override
    public FlowerState flowerState(int f) {
        return flowerState[f];
    }

    @Override
    public double flowerPollenMean(int f) {
        return flowerPollenMean[f];
    }

    @Override
    public boolean flowerFresh(int f) {
        return flowerFresh[f];
    }

    @Override
    public double flowerLastCheckS(int f) {
        return flowerLastCheckS[f];
    }

    @Override
    public PartnerPreset partnerPreset() {
        return partnerPreset;
    }

    @Override
    public long worldVersion() {
        return worldVersion;
    }

    @Override
    public double frameAgeS() {
        return frameAgeS;
    }
}
