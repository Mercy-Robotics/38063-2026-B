package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.sim.shot.CellContact;
import org.firstinspires.ftc.teamcode.sim.shot.ContactShape;
import org.firstinspires.ftc.teamcode.sim.shot.ShotRig;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.firstinspires.ftc.teamcode.sim.shot.TruthFlight;
import org.firstinspires.ftc.teamcode.sim.shot.TruthLaunch;

/**
 * A launch in the match sim: {@link TruthLaunch}, {@link TruthFlight}, and {@link CellContact} fly it at the red
 * HIVE's up CELL (match scenarios play RED). A ball arriving during a swing bounces out [est].
 */
public final class BallLaunch {
    /** The truth world (true coefficients, noise, per-ball draws). */
    public final ShotTruthWorld truth;
    private final TruthLaunch launch = ShotRig.RobotModel.truthLaunch();
    private final TruthLaunch.Mech mech = new TruthLaunch.Mech();
    private final TruthFlight flight = new TruthFlight();
    private final ShotTruthWorld.Ball truthBall = new ShotTruthWorld.Ball();
    private final CellContact.Cell[] cells = new CellContact.Cell[2];
    private final CellContact[] scenes = new CellContact[2];
    public final CellContact.Result result = new CellContact.Result();

    /** Launch and outcome counters. */
    public int launches;
    public int made;
    /** The last launch: exit speed (m/s), the wheel before and after (rad/s), and its outcome. */
    public double lastExitMps;
    public double lastWheelBefore;
    public double lastWheelAfter;
    public CellContact.Outcome lastOutcome;

    /** Watches launches for the sim view; read only. */
    public interface Watcher {
        /** {@code b} was launched at {@code nowNs}; {@link #sampleLast} gives its true path. */
        void launched(Ball b, long nowNs, BallLaunch from);
    }

    /** The launch watcher (null: none, the  form). */
    public Watcher watcher;
    private final double[] release = new double[9];
    private final TruthFlight replay = new TruthFlight();
    /** Physical mode: the ball flies on as a live body. */
    boolean live;
    private int lastScene;
    private double lastEndS;

    public BallLaunch(ShotTruthWorld.Kind kind, long seed) {
        truth = new ShotTruthWorld(kind, seed, ShotRig.RobotModel.robotValues());
        for (int k = 0; k < 2; k++) {
            int code = k == 0 ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP;
            cells[k] = ShotRig.fieldCell(code);
            scenes[k] = new CellContact();
            cells[k].addTo(scenes[k], truth.corCell, truth.muCell);
            scenes[k].add(new ContactShape.Ground(0.0, truth.corTile, truth.muTile));
        }
    }

    /** Launches {@code b} now: fills its flight result and returns the main-shaft speed after the ball. */
    double launch(Ball b, RobotTruth r, Hives hives, long nowNs, double feedMps) {
        truth.newBall(b.piece == Ball.POLLEN ? ShotTruthWorld.POLLEN : ShotTruthWorld.NECTAR, truthBall);
        mech.piece = truthBall.piece;
        mech.xM = r.xM();
        mech.yM = r.yM();
        mech.thetaRad = r.headingRad();
        mech.vxMps = r.vxMps();
        mech.vyMps = r.vyMps();
        mech.omegaRadPerS = r.omegaRadPerS();
        mech.turretRad = r.turretRad();
        mech.turretRateRadPerS = r.turretRateRadPerS();
        mech.hoodRad = r.hoodRad();
        mech.liftM = r.liftM();
        mech.wheelRadPerS = Math.max(0.0, r.flywheelMainRadPerS());
        mech.feedMps = feedMps;
        lastWheelBefore = mech.wheelRadPerS;
        launch.launch(truth, truthBall, mech, flight);
        lastExitMps = launch.exitMps;
        launches++;
        int k = hives.audUpAt(Hives.RED, nowNs) ? 0 : 1;
        flight.save(release);
        if (live) {
            b.fly.ball(truthBall, truth.rhoKgM3, truth.gMps2);
            b.bodyPiece = b.piece;
            b.outNs = Long.MIN_VALUE;
            b.fly.restore(release);
            b.fly.tS = 0.0;
            b.asleep = false;
            b.shot = true;
        }
        scenes[k].flyCell(flight, cells[k], 4.0, result);
        lastScene = k;
        lastEndS = flight.tS;
        lastOutcome = result.outcome;
        b.landNs = nowNs + (long) (flight.tS * 1e9);
        b.landHive = Hives.RED;
        b.landsInCell = result.made && !hives.movingAt(Hives.RED, nowNs);
        if (b.landsInCell && !live) {
            made++;
        }
        double rb = b.radius();
        double[] w = org.firstinspires.ftc.teamcode.sim.SimTruth.wall;
        if (live) {
            b.x = release[0];
            b.y = release[1];
            b.z = release[2];
            b.vx = release[3];
            b.vy = release[4];
            b.where = Ball.Where.FLIGHT;
            lastWheelAfter = Math.max(0.0, launch.omegaAfter);
            if (watcher != null) {
                watcher.launched(b, nowNs, this);
            }
            return lastWheelAfter;
        }
        b.x = Math.max(rb + w[0], Math.min(w[1] - rb, flight.s[0]));
        b.y = Math.max(rb + w[2], Math.min(w[3] - rb, flight.s[1]));
        b.vx = 0.0;
        b.vy = 0.0;
        b.ux = 0.0;
        b.uy = 0.0;
        b.landVx = flight.s[3];
        b.landVy = flight.s[4];
        b.where = Ball.Where.FLIGHT;
        lastWheelAfter = Math.max(0.0, launch.omegaAfter);
        if (watcher != null) {
            watcher.launched(b, nowNs, this);
        }
        return lastWheelAfter;
    }

    /** The match's mean air drag of a ball (1/m). */
    double dragPerM(int piece) {
        int p = piece == Ball.POLLEN ? ShotTruthWorld.POLLEN : ShotTruthWorld.NECTAR;
        double d = truth.diameterMeanM[p];
        return truth.rhoKgM3 * truth.cdMean[p] * Math.PI * d * d / (8.0 * truth.massMeanKg[p]);
    }

    /** A ball body for a ball that was not launched (staged or spilled). */
    void body(Ball b) {
        truth.newBall(b.piece == Ball.POLLEN ? ShotTruthWorld.POLLEN : ShotTruthWorld.NECTAR, truthBall);
        b.fly.ball(truthBall, truth.rhoKgM3, truth.gMps2);
    }

    /** Flight time of the last launch, release to its end (settled in the cup, on the tiles, or the 4 s limit), s. */
    public double lastFlightS() {
        return lastEndS;
    }

    /**
     * The last launch's true path, flown again on a copy: x, y, z (frame F, m) every {@code everyS} plus the end,
     * at most {@code max} points. Changes no sim state; returns the count.
     */
    public int sampleLast(double everyS, double[] xyz, int max) {
        replay.ball(truthBall, truth.rhoKgM3, truth.gMps2);
        replay.restore(release);
        replay.tS = 0.0;
        int n = 0;
        double nextS = 0.0;
        while (n < max) {
            if (replay.tS >= nextS - 1e-9 || replay.tS >= lastEndS - 1e-9) {
                xyz[3 * n] = replay.s[0];
                xyz[3 * n + 1] = replay.s[1];
                xyz[3 * n + 2] = replay.s[2];
                n++;
                nextS += everyS;
            }
            if (replay.tS >= lastEndS - 1e-9) {
                break;
            }
            scenes[lastScene].advance(replay, TruthFlight.STEP_S);
        }
        return n;
    }
}
