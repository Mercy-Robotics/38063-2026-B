package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.sim.shot.CellContact;
import org.firstinspires.ftc.teamcode.sim.shot.ShotRig;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.firstinspires.ftc.teamcode.sim.shot.TruthFlight;
import org.firstinspires.ftc.teamcode.sim.shot.TruthLaunch;

/**
 * A ball leaving the wheels in the match sim (TEST-PLAN.md 6.4): the M4 truth pieces, unchanged. {@link TruthLaunch}
 * turns the true wheel speed, hood, turret, lift, and chassis motion at release into the ball's state (with the
 * world's shot-to-shot noise) and the wheel's speed after the ball (the dip); {@link TruthFlight} and
 * {@link CellContact} fly it against the red HIVE's up CELL with the tiles under it. A ball that settles in the cup is
 * IN; any other ends on the floor where its flight ended.
 *
 * <p>Only the red HIVE's CELLs are in the contact scene (the match scenarios play RED); a ball toward the blue HIVE
 * lands on the floor. The CELL follows the HIVE's state at release (AUD UP or REAR UP); a ball arriving while the HIVE
 * swings bounces out [est].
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
    private final CellContact.Result result = new CellContact.Result();

    /** Launch and outcome counters. */
    public int launches;
    public int made;
    /** The last launch: exit speed (m/s), the wheel before and after (rad/s), and its outcome. */
    public double lastExitMps;
    public double lastWheelBefore;
    public double lastWheelAfter;
    public CellContact.Outcome lastOutcome;

    /** Watches launches for the sim view ({@code sim/view/FlightTrack}); it reads only and never changes a flight. */
    public interface Watcher {
        /** {@code b} was launched at {@code nowNs}; {@link #sampleLast} gives its true path. */
        void launched(Ball b, long nowNs, BallLaunch from);
    }

    /** The launch watcher (null: none, the M5 form). */
    public Watcher watcher;
    private final double[] release = new double[9];
    private final TruthFlight replay = new TruthFlight();
    private int lastScene;
    private double lastEndS;

    public BallLaunch(ShotTruthWorld.Kind kind, long seed) {
        truth = new ShotTruthWorld(kind, seed, ShotRig.RobotModel.robotValues());
        for (int k = 0; k < 2; k++) {
            int code = k == 0 ? HiveModel.FIT_AUD_UP : HiveModel.FIT_REAR_UP;
            cells[k] = ShotRig.fieldCell(code);
            scenes[k] = new CellContact();
            cells[k].addTo(scenes[k], truth.corCell, truth.muCell);
            scenes[k].add(new CellContact.Ground(0.0, ShotTruthWorld.COR_TILE, ShotTruthWorld.MU_TILE));
        }
    }

    /**
     * Launches {@code b} from the robot now: fills its flight result ({@link Ball#landNs}, {@link Ball#landsInCell},
     * the landing point) and returns the main-shaft speed after the ball.
     */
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
        scenes[k].flyCell(flight, cells[k], 4.0, result);
        lastScene = k;
        lastEndS = flight.tS;
        lastOutcome = result.outcome;
        b.landNs = nowNs + (long) (flight.tS * 1e9);
        b.landHive = Hives.RED;
        b.landsInCell = result.made && !hives.movingAt(Hives.RED, nowNs);
        if (b.landsInCell) {
            made++;
        }
        double rb = b.radius();
        double size = FieldConfig.FIELD_SIZE_M;
        b.x = Math.max(rb, Math.min(size - rb, flight.s[0]));
        b.y = Math.max(rb, Math.min(size - rb, flight.s[1]));
        b.vx = 0.0;
        b.vy = 0.0;
        b.where = Ball.Where.FLIGHT;
        lastWheelAfter = Math.max(0.0, launch.omegaAfter);
        if (watcher != null) {
            watcher.launched(b, nowNs, this);
        }
        return lastWheelAfter;
    }

    /** Flight time of the last launch, release to its end (settled in the cup, on the tiles, or the 4 s limit), s. */
    public double lastFlightS() {
        return lastEndS;
    }

    /**
     * The last launch's true path, flown again from its release state on its own flight copy through the same scene
     * (the same steps and contacts, so the same path): x, y, z (frame F, m) every {@code everyS} from the release, then
     * the end point; at most {@code max} points. Draws nothing and changes no sim state. Returns the points written.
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
