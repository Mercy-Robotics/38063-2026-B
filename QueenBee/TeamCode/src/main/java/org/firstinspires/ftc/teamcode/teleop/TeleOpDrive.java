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
 * The TeleOp {@link DriveStep} (step 10). The first of these that applies drives: zero (not RUNNING, or the G404 end
 * cut), the forced park, a running assist, the {@link External} command, the sticks. Then {@link SpeedBudget}, the
 * avoider (AUTONOMOUS mode only, never on the sticks or a PARKED hold), and {@link AccelCaps}. <p> The sticks' frame is
 * {@code RobotState.driverHeadingRad} less an offset, so vision never rotates the sticks and the View hold never zeroes
 * the gyro. The offset starts at the alliance's driver wall.
 */
public final class TeleOpDrive implements DriveStep {
    private static final double SPEED_LIFT_UP = 0.6;
    private static final double SPEED_SHOT_ARMED = 1.0;
    private static final double SPEED_WALL_NEAR = 0.5;
    private static final double WALL_NEAR_M = 0.25;
    private static final double SPEED_ASSIST = 0.8;
    /** Scale per second. */
    private static final double SPEED_SLEW_PER_S = 4.0;

    /** The autonomy's drive command: robot-frame powers before the caps. */
    public interface External {
        boolean active();

        double forward();

        double left();

        double turn();

        /** Fraction of full, 0 to 1. */
        double speedCap();
    }

    private final DriverIntent intent;
    private final TeleOpDriveMixer mixer;
    private final SpeedBudget budget = new SpeedBudget();
    private final AccelCaps caps;
    private final TuningView view;
    private final double[] w = new double[4];
    private final int slotSlow;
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
    }

    /** The filter for machine-made commands and the world it reads (null: none). Setup only. */
    public void setAvoidance(LocalAvoider a, WorldStep w) {
        avoider = a != null ? a : LocalAvoider.PASS;
        world = w != null ? w : WorldStep.NONE;
        intent.assists().setWorld(world);
    }

    public void setExternal(External e) {
        external = e;
    }

    /** The avoidance result of the last machine-made command (cleared on a sticks loop). */
    public AvoidResult avoid() {
        return avoid;
    }

    /** The {@link External} command drove on the last step. */
    public boolean externalDrove() {
        return externalDrove;
    }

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
        double heading = Double.isFinite(s.headingRad) ? s.headingRad : 0.0;
        // the fused heading only before the seed
        double driverHeading = Double.isFinite(s.driverHeadingRad) ? s.driverHeadingRad : heading;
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
            budget.ask(SpeedBudget.Limit.SLOW_HOLD, slotSlow >= 0 ? view.getDouble(slotSlow) : 0.4);
        }
        if (sup.lift != SuperState.Lift.DOWN) {
            budget.ask(SpeedBudget.Limit.LIFT_BAND, SPEED_LIFT_UP);
        }
        if (s.requests.fireAsked && (intent.mode() == TeleOpMode.AUTO_SCORE
                || intent.mode() == TeleOpMode.AUTONOMOUS)) {
            budget.ask(SpeedBudget.Limit.SHOT_ARMED, SPEED_SHOT_ARMED);
        }
        if (wallNear(in)) {
            budget.ask(SpeedBudget.Limit.WALL_NEAR, SPEED_WALL_NEAR);
        }
        Assists a = intent.assists();
        double f;
        double l;
        double t;
        DriveOutputs.Source src = DriveOutputs.Source.ASSIST;
        externalDrove = false;
        boolean machine = true;
        if (park.takeoverEvent()) {
            // slew from the robot's own motion, not from the driver's command: a robot held against a wall by the sticks
            // would otherwise sit still while that command ramps down, and the park would call it a stall
            double c = StrictMath.cos(heading);
            double sn = StrictMath.sin(heading);
            double vx = zeroNaN(s.vxMPerS) / AccelCaps.FULL_POWER_SPEED_MPS;
            double vy = zeroNaN(s.vyMPerS) / AccelCaps.FULL_POWER_SPEED_MPS;
            caps.reset(c * vx + sn * vy, -sn * vx + c * vy, caps.turn(), heading);
        }
        if (park.active()) {
            budget.ask(SpeedBudget.Limit.FORCED_PARK, 1.0);
            double k = budget.update(ctx.dtS, SPEED_SLEW_PER_S);
            f = park.forward() * k;
            l = park.left() * k;
            t = park.turn() * k;
        } else if (a.driving()) {
            budget.ask(SpeedBudget.Limit.ASSIST, SPEED_ASSIST);
            double k = budget.update(ctx.dtS, SPEED_SLEW_PER_S);
            f = a.forward() * k;
            l = a.left() * k;
            t = a.turn() * k;
        } else if (external != null && external.active() && !a.takenOver()) {
            budget.ask(SpeedBudget.Limit.ASSIST, Math.max(0.0, Math.min(1.0, external.speedCap())));
            double k = budget.update(ctx.dtS, SPEED_SLEW_PER_S);
            f = external.forward() * k;
            l = external.left() * k;
            t = external.turn() * k;
            externalDrove = true;
        } else {
            machine = false;
            double k = budget.update(ctx.dtS, SPEED_SLEW_PER_S);
            boolean field = intent.fieldCentric() && !a.takenOver();
            mixer.mix(intent.reader().driveForward(), intent.reader().driveLeft(), intent.reader().turnCcw(),
                    intent.collecting(), field, field ? driverHeading - frameOffsetRad : Double.NaN, s.omegaRadPerS, k);
            f = mixer.forward();
            l = mixer.left();
            t = mixer.turn();
            src = DriveOutputs.Source.STICKS;
        }
        if (machine && avoider != LocalAvoider.PASS && intent.mode() == TeleOpMode.AUTONOMOUS && !park.parked()
                && !park.besidePartner(s)) {
            // robot-frame powers -> field velocity -> the filter -> powers
            double vFull = AccelCaps.FULL_POWER_SPEED_MPS;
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

    /** The field heading that points away from the alliance's driver wall. */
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
        return mm > 0.0 && Double.isFinite(mm) && mm / 1000.0 < WALL_NEAR_M;
    }

    private static double zeroNaN(double v) {
        return Double.isFinite(v) ? v : 0.0;
    }

    public SpeedBudget budget() {
        return budget;
    }

    public DriveOutputs.Source lastSource() {
        return lastSource;
    }
}
