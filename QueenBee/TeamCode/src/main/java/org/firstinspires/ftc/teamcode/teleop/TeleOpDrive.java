package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.MecanumMath;
import org.firstinspires.ftc.teamcode.drive.SpeedBudget;
import org.firstinspires.ftc.teamcode.drive.TeleOpDriveMixer;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult;
import org.firstinspires.ftc.teamcode.nav.avoid.LocalAvoider;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.world.WorldStep;

/**
 * The TeleOp {@link DriveStep} (step 10; PORT-MAP.md 6.6, 7; M5-PLAN.md 6 TELEOP): one command, in this order,
 * <ol>
 *   <li>the end of TeleOp (0:00.3, G404) and a phase other than RUNNING: zero;</li>
 *   <li>the forced park's command ({@link ForcedPark}, no takeover by the sticks);</li>
 *   <li>a running assist ({@link Assists}: score spot, FLOWER dock, park), unless a hard stick push took over;</li>
 *   <li>the sticks ({@link TeleOpDriveMixer}: radial deadband, squared, turn scale, halved while collecting, skew
 *   compensation; field-centric in the driver's frame unless Menu chose robot-centric or a takeover stands);</li>
 * </ol>
 * then {@link SpeedBudget} (named limits, lowest wins, slewed) and {@link AccelCaps} (the robot-frame box at the lift
 * key), the wheel mix, and NaN powers to 0. The driver's frame is the driver's heading view less the offset the View
 * hold stores (it never zeroes the gyro). The driver's heading view is {@code RobotState.driverHeadingRad}
 * (LOCALIZATION.md 8.8: vision never rotates the sticks; the IMU heading on {@code HEADING_DISAGREE}), the fused heading
 * only before the seed. The offset starts at the INIT alliance's driver wall: 0 for RED, pi for BLUE (the half-turn flip,
 * {@code FieldFrames.flip}; PORT-MAP.md F19; M6's AUTO hand-off sets it from AUTO). Every decision is made in step 7
 * ({@link DriverIntent}); this step only applies it. Allocation-free after construction.
 * <p>
 * AUTONOMY.md 8 and 9: an {@link External} command (the AUTONOMOUS mode's navigation drive step) ranks after the forced
 * park and the assists and before the sticks, and drives only while it is active; the driver's hard push and every
 * assist hold win over it (the autonomy clears it then). In the AUTONOMOUS mode only, every machine-made command (the
 * forced park until it is PARKED, an assist, the external one) then passes the {@link LocalAvoider}
 * ({@link #setAvoidance}; default {@link LocalAvoider#PASS}): the robot-frame powers become a field velocity, the filter
 * slows, stops, slides along the HIVE frame, or backs off, and the result goes back to powers. The other modes (the
 * default competition TeleOp included) keep their commands unfiltered until the webcam robot tracks are validated on
 * the robot, and a PARKED hold is never filtered (a partner parked against us must not move us off the spot). The
 * sticks are never filtered: the driver drives.
 */
public final class TeleOpDrive implements DriveStep {
    /** A machine-made drive command (robot-frame powers before the caps), read at step 10 (AUTONOMY.md 9). */
    public interface External {
        /** The command drives this loop. */
        boolean active();

        double forward();

        double left();

        double turn();

        /** Speed cap (fraction of full, 0 to 1). */
        double speedCap();
    }

    private final DriverIntent intent;
    private final TeleOpDriveMixer mixer;
    private final SpeedBudget budget = new SpeedBudget();
    private final AccelCaps caps;
    private final TuningView view;
    private final double[] w = new double[4];
    private final int slotSlow;
    private final int slotLiftUp;
    private final int slotShot;
    private final int slotWall;
    private final int slotWallM;
    private final int slotAssist;
    private final int slotSlew;
    private final int slotFullSpeed;
    private final AvoidResult avoid = new AvoidResult();
    private LocalAvoider avoider = LocalAvoider.PASS;
    private WorldStep world = WorldStep.NONE;
    private External external;
    private boolean externalDrove;
    private double frameOffsetRad;
    private boolean frameSet;
    private DriveOutputs.Source lastSource = DriveOutputs.Source.NONE;

    public TeleOpDrive(DriverIntent intent, TeleOpDriveMixer mixer, AccelCaps caps, TuningView view) {
        this.intent = intent;
        this.mixer = mixer;
        this.caps = caps;
        this.view = view;
        slotSlow = view.slotOf("TeleOp.SPEED_SLOW_HOLD", 0);
        slotLiftUp = view.slotOf("TeleOp.SPEED_LIFT_UP", 0);
        slotShot = view.slotOf("TeleOp.SPEED_SHOT_ARMED", 0);
        slotWall = view.slotOf("TeleOp.SPEED_WALL_NEAR", 0);
        slotWallM = view.slotOf("TeleOp.WALL_NEAR_M", 0);
        slotAssist = view.slotOf("TeleOp.SPEED_ASSIST", 0);
        slotSlew = view.slotOf("TeleOp.SPEED_SLEW_PER_S", 0);
        slotFullSpeed = view.slotOf("DriveAccel.FULL_POWER_SPEED_MPS", 0);
    }

    /**
     * The avoidance filter for machine-made commands and the world it reads (null: {@link LocalAvoider#PASS}, an empty
     * world). Setup only.
     */
    public void setAvoidance(LocalAvoider a, WorldStep w) {
        avoider = a != null ? a : LocalAvoider.PASS;
        world = w != null ? w : WorldStep.NONE;
    }

    /** The AUTONOMOUS mode's command (null: none). Setup only. */
    public void setExternal(External e) {
        external = e;
    }

    /** The avoidance result of the last machine-made command (cleared on a sticks loop). */
    public AvoidResult avoid() {
        return avoid;
    }

    /** The external command drove on the last step. */
    public boolean externalDrove() {
        return externalDrove;
    }

    private double tuned(int s, double fallback) {
        return s >= 0 ? view.getDouble(s) : fallback;
    }

    /** A new OpMode. */
    public void reset() {
        budget.reset();
        caps.reset(0.0, 0.0, 0.0, 0.0);
        frameOffsetRad = 0.0;
        frameSet = false;
        lastSource = DriveOutputs.Source.NONE;
    }

    @Override
    public void step(Inputs in, RobotState s, LoopContext ctx, DriveOutputs out) {
        double tS = ctx.tS;
        double heading = finite(s.headingRad) ? s.headingRad : 0.0;
        // the sticks' frame: the driver's heading view (vision never rotates it), the fused heading before the seed
        double driverHeading = finite(s.driverHeadingRad) ? s.driverHeadingRad : heading;
        if (!frameSet) {
            frameOffsetRad = startFrameOffsetRad(intent.alliance());
        }
        ForcedPark park = intent.forcedPark();
        if (in.match.phase != MatchInputs.Phase.RUNNING || in.match.opModeKind == MatchInputs.Kind.AUTO
                || park.outputsCut(tS) || intent.stopped()) {
            stop(out, heading);
            return;
        }
        frameSet = true; // the alliance is final at START
        if (intent.headingResetEvent()) {
            frameOffsetRad = driverHeading;
        }
        SuperState sup = s.sup;
        double key = Assists.liftKey(sup);
        budget.begin();
        if (intent.slowHeld()) {
            budget.ask(SpeedBudget.Limit.SLOW_HOLD, tuned(slotSlow, 0.4));
        }
        if (sup.lift != SuperState.Lift.DOWN) {
            budget.ask(SpeedBudget.Limit.LIFT_BAND, tuned(slotLiftUp, 0.6));
        }
        if (s.requests.fireAsked && (intent.mode() == TeleOpMode.AUTO_SCORE || intent.mode() == TeleOpMode.AUTONOMOUS)) {
            budget.ask(SpeedBudget.Limit.SHOT_ARMED, tuned(slotShot, 1.0));
        }
        if (wallNear(in)) {
            budget.ask(SpeedBudget.Limit.WALL_NEAR, tuned(slotWall, 0.5));
        }
        Assists a = intent.assists();
        double f;
        double l;
        double t;
        DriveOutputs.Source src;
        externalDrove = false;
        boolean machine = true;
        if (park.active()) {
            f = park.forward();
            l = park.left();
            t = park.turn();
            src = DriveOutputs.Source.ASSIST;
            budget.ask(SpeedBudget.Limit.FORCED_PARK, 1.0);
            double k = budget.update(ctx.dtS, tuned(slotSlew, 4.0));
            f *= k;
            l *= k;
            t *= k;
        } else if (a.driving()) {
            budget.ask(SpeedBudget.Limit.ASSIST, tuned(slotAssist, 0.8));
            double k = budget.update(ctx.dtS, tuned(slotSlew, 4.0));
            f = a.forward() * k;
            l = a.left() * k;
            t = a.turn() * k;
            src = DriveOutputs.Source.ASSIST;
        } else if (external != null && external.active() && !a.takenOver()) {
            budget.ask(SpeedBudget.Limit.ASSIST, Math.max(0.0, Math.min(1.0, external.speedCap())));
            double k = budget.update(ctx.dtS, tuned(slotSlew, 4.0));
            f = external.forward() * k;
            l = external.left() * k;
            t = external.turn() * k;
            src = DriveOutputs.Source.ASSIST;
            externalDrove = true;
        } else {
            machine = false;
            double k = budget.update(ctx.dtS, tuned(slotSlew, 4.0));
            boolean field = intent.fieldCentric() && !a.takenOver();
            mixer.mix(intent.reader().driveForward(), intent.reader().driveLeft(), intent.reader().turnCcw(),
                    intent.collecting(), field, field ? driverHeading - frameOffsetRad : Double.NaN, s.omegaRadPerS, k);
            f = mixer.forward();
            l = mixer.left();
            t = mixer.turn();
            src = DriveOutputs.Source.STICKS;
        }
        if (machine && avoider != LocalAvoider.PASS && intent.mode() == TeleOpMode.AUTONOMOUS && !park.parked()) {
            // AUTONOMY.md 8: robot-frame powers -> field velocity -> the filter -> powers
            double vFull = tuned(slotFullSpeed, 1.0);
            double c = StrictMath.cos(heading);
            double sn = StrictMath.sin(heading);
            double fz = zeroNaN(f);
            double lz = zeroNaN(l);
            double vx = (c * fz - sn * lz) * vFull;
            double vy = (sn * fz + c * lz) * vFull;
            avoider.filter(s, world.view(), tS, vx, vy, zeroNaN(t), avoid);
            double ax = avoid.vxMps / vFull;
            double ay = avoid.vyMps / vFull;
            f = c * ax + sn * ay;
            l = -sn * ax + c * ay;
            t = avoid.omegaRadPerS;
        } else {
            avoid.clear();
        }
        caps.limit(zeroNaN(f), zeroNaN(l), zeroNaN(t), key, heading, ctx.dtS);
        MecanumMath.wheels(caps.forward(), caps.left(), caps.turn(), w);
        out.setAll(zeroNaN(w[0]), zeroNaN(w[1]), zeroNaN(w[2]), zeroNaN(w[3]), src);
        lastSource = src;
    }

    /** The driver's frame offset at START: the field heading that points away from the alliance's driver wall. */
    public static double startFrameOffsetRad(Alliance a) {
        return a == Alliance.BLUE ? Math.PI : 0.0;
    }

    private void stop(DriveOutputs out, double heading) {
        externalDrove = false;
        avoid.clear();
        out.setAll(0.0, 0.0, 0.0, 0.0, DriveOutputs.Source.NONE);
        caps.reset(0.0, 0.0, 0.0, heading);
        budget.reset();
        lastSource = DriveOutputs.Source.NONE;
    }

    private boolean wallNear(Inputs in) {
        int fr = WallSensorInputs.FRONT;
        WallSensorInputs wl = in.walls;
        if (!wl.connected[fr] || wl.timedOut[fr]) {
            return false;
        }
        double mm = wl.raw[fr];
        return mm > 0.0 && finite(mm) && mm / 1000.0 < tuned(slotWallM, 0.25);
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    private static double zeroNaN(double v) {
        return finite(v) ? v : 0.0;
    }

    /** The speed budget (the Driver Station names its reason). */
    public SpeedBudget budget() {
        return budget;
    }

    /** The driver's frame offset (rad): the field heading at the last View hold. */
    public double frameOffsetRad() {
        return frameOffsetRad;
    }

    /** Who drove on the last step. */
    public DriveOutputs.Source lastSource() {
        return lastSource;
    }
}
