package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.drive.DockController;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.DriveToPose;
import org.firstinspires.ftc.teamcode.drive.MecanumMath;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult;
import org.firstinspires.ftc.teamcode.nav.avoid.LocalAvoider;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.world.WorldStep;

/**
 * The AUTO drive step: follows the shared {@link DriveGoal} the executor wrote. A {@code MODE_POSE} goal tagged
 * FLOWER_PULL near a FLOWER axis is the dock, run by {@link DockController}; every other command passes the {@link
 * LocalAvoider}.
 * <b>G409 fall hold:</b> for {@link SpillFallZone#FALL_S} after the world sees our HIVE start a TIP, the robot brakes
 * rather than stand in or drive into the falling balls; a dock already running is left alone.
 * With no seeded pose, or pose trust LOST, the robot brakes until trust returns. Allocation-free.
 */
public final class AutoDriveStep implements DriveStep {
    /** A dock goal lies this close to a FLOWER axis (m): the pre-dock is farther, the dock nearer. */
    public static final double DOCK_MATCH_M = 0.45;
    /** Longer than the executor's own leg timeouts (s), which end a task first. */
    public static final double POSE_TIMEOUT_S = 10.0;
    /** How far ahead the fall hold looks at the commanded speed (s). */
    public static final double FALL_LOOKAHEAD_S = 0.4;

    private final DriveGoal goal;
    private final AccelCaps caps;
    private final DriveToPose toPose;
    private final DriveToPose dockPose;
    private final DockController dock;
    private final double[] w = new double[DriveOutputs.WHEELS];
    private final TuningView view;
    private final AvoidResult avoid = new AvoidResult();
    private LocalAvoider avoider = LocalAvoider.PASS;
    private WorldStep world = WorldStep.NONE;
    private boolean haveGoal;
    private double gx;
    private double gy;
    private double gh;
    private double gTol;
    private double gCap;
    private boolean docking;
    private double headingErr;
    private boolean following;
    private boolean lastMidTip;
    private boolean upAudBeforeTip = true;
    private double tipSeenS = Double.NaN;
    private boolean fallHold;
    public AutoDriveStep(DriveGoal goal, TuningView view) {
        this.goal = goal;
        this.caps = new AccelCaps(view);
        this.toPose = new DriveToPose(caps);
        this.dockPose = new DriveToPose(caps);
        this.dock = new DockController(dockPose);
        this.view = view;
    }

    /** The avoidance filter and the world it reads; null for none. Setup only. */
    public void setAvoidance(LocalAvoider a, WorldStep w) {
        avoider = a != null ? a : LocalAvoider.PASS;
        world = w != null ? w : WorldStep.NONE;
    }

    /** The avoidance result of the last loop (cleared while stopped). */
    public AvoidResult avoid() {
        return avoid;
    }

    /** The last loop held still for the G409 fall keep-out. */
    public boolean fallHolding() {
        return fallHold;
    }

    public DockController dock() {
        return dock;
    }

    /** True while the dock runs. */
    public boolean docking() {
        return docking;
    }

    @Override
    public void step(Inputs in, RobotState s, LoopContext ctx, DriveOutputs out) {
        double h = finite(s.headingRad) ? s.headingRad : 0.0;
        following = false;
        headingErr = 0.0;
fallHold = false;
        trackTip(world.view().midTip(), world.view().ourUpIsAudience(), ctx.tS);
        if (in.match.phase != MatchInputs.Phase.RUNNING || goal.mode == DriveGoal.MODE_NONE
                || goal.mode == DriveGoal.MODE_HOLD) {
            stop(out, h);
            return;
        }
        if (!s.poseValid || s.loc.trust == Trust.LOST) {
stop(out, h);
            return;
        }
        SuperState sup = s.sup;
        double key = AccelCaps.liftKey(sup.liftKnown, sup.liftM, Double.NaN);
        double dt = ctx.dtS;
        double f;
        double l;
        double t;
        int axis = goal.taskKind == TaskKind.FLOWER_PULL.ordinal() && goal.mode == DriveGoal.MODE_POSE
                ? nearFlower(goal.goalXM, goal.goalYM) : -1;
        if (axis >= 0) {
            if (!docking) {
                toPose.cancel();
                dock.start(axisX(axis), axisY(axis));
                docking = true;
            }
            boolean swept = sup.shovel == SuperState.Shovel.DOCK || sup.shovel == SuperState.Shovel.SEAT
                    || sup.shovel == SuperState.Shovel.DRAIN;
            boolean backOff = sup.shovel == SuperState.Shovel.BACK_OFF;
            double a = caps.alongRobot(key, 1.0, 0.0);
            dock.step(s.xM, s.yM, h, s.vxMPerS, s.vyMPerS, key, dt, frontRangeM(in), swept, backOff, a);
            f = dock.forward();
            l = dock.left();
            t = dock.turn();
            following = dock.active();
        } else {
            if (docking) {
                dock.cancel();
                docking = false;
            }
            if (!haveGoal || changed()) {
                gx = goal.goalXM;
                gy = goal.goalYM;
                gh = goal.goalHeadingRad;
                gTol = goal.tolM;
                gCap = goal.speedCap;
                haveGoal = true;
                toPose.setGoal(gx, gy, gh, Double.NaN, 0.0, gTol, Math.max(goal.tolRad, 0.02), POSE_TIMEOUT_S,
                        Math.max(0.05, Math.min(1.0, gCap)));
            }
            toPose.step(s.xM, s.yM, h, s.vxMPerS, s.vyMPerS, key, dt);
            f = toPose.forward();
            l = toPose.left();
            t = toPose.turn();
            following = toPose.active() && !toPose.done();
            headingErr = FieldFrames.wrapRad(gh - h);
        }
double vFull = AccelCaps.FULL_POWER_SPEED_MPS;
double c = StrictMath.cos(h);
double sn = StrictMath.sin(h);
double fz = zeroNaN(f);
double lz = zeroNaN(l);
double vx = (c * fz - sn * lz) * vFull;
double vy = (sn * fz + c * lz) * vFull;
if (!docking && fallWindow(ctx.tS)) {
    double ax = s.xM + vx * FALL_LOOKAHEAD_S;
    double ay = s.yM + vy * FALL_LOOKAHEAD_S;
            boolean red = in.match.alliance != Alliance.BLUE;
            if (inFallZone(red, upAudBeforeTip, s.xM, s.yM, h) || inFallZone(red, upAudBeforeTip, ax, ay, h)) {
                // the goal is kept and resumes after the window
                fallHold = true;
avoid.clear();
                out.setAll(0.0, 0.0, 0.0, 0.0, DriveOutputs.Source.ASSIST);
                out.brake = true;
                caps.reset(0.0, 0.0, 0.0, h);
                return;
            }
        }
if (avoider != LocalAvoider.PASS) {
    avoider.filter(s, world.view(), ctx.tS, vx, vy, zeroNaN(t), avoid);
            double ax = avoid.vxMps / vFull;
            double ay = avoid.vyMps / vFull;
            f = c * ax + sn * ay;
            l = -sn * ax + c * ay;
            t = avoid.omegaRadPerS;
        } else {
            avoid.clear();
        }
        caps.limit(zeroNaN(f), zeroNaN(l), zeroNaN(t), key, h, dt);
        MecanumMath.wheels(caps.forward(), caps.left(), caps.turn(), w);
        out.setAll(zeroNaN(w[0]), zeroNaN(w[1]), zeroNaN(w[2]), zeroNaN(w[3]), DriveOutputs.Source.ASSIST);
    }

    /** The up side before the rising edge names the CELL that tips. */
    private void trackTip(boolean midTip, boolean upAud, double tS) {
        if (midTip && !lastMidTip) {
            tipSeenS = tS;
        } else if (!midTip) {
            upAudBeforeTip = upAud;
        }
        lastMidTip = midTip;
    }

    private boolean fallWindow(double tS) {
        return !Double.isNaN(tipSeenS) && tS >= tipSeenS && tS - tipSeenS <= SpillFallZone.FALL_S;
    }

    /**
     * Whether our footprint at (x, y, h) (field frame) is inside the fall keep-out of our HIVE's {@code audienceCell}.
     */
    static boolean inFallZone(boolean red, boolean audienceCell, double x, double y, double h) {
        double cx = red ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
        double cy = FieldConfig.FIELD_SIZE_M / 2.0 + (audienceCell ? -1.0 : 1.0) * FieldConfig.HIVE_AIM_OUT_M;
        return SpillFallZone.footprintDistance(cx, cy, x, y, h) < SpillFallZone.RADIUS_M;
    }

    private boolean changed() {
        return goal.goalXM != gx || goal.goalYM != gy || goal.goalHeadingRad != gh || goal.tolM != gTol
                || goal.speedCap != gCap;
    }

    private void stop(DriveOutputs out, double h) {
        avoid.clear();
        out.setAll(0.0, 0.0, 0.0, 0.0, DriveOutputs.Source.NONE);
        out.brake = true;
        caps.reset(0.0, 0.0, 0.0, h);
        toPose.cancel();
        haveGoal = false;
        if (docking) {
            dock.cancel();
            docking = false;
        }
    }

    /** The FLOWER (0..3, field order) whose axis is within {@link #DOCK_MATCH_M} of a point, or -1. */
    static int nearFlower(double x, double y) {
        for (int f = 0; f < FieldPoints.FLOWER_CENTERS_IN.length; f++) {
            double dx = axisX(f) - x;
            double dy = axisY(f) - y;
            if (dx * dx + dy * dy <= DOCK_MATCH_M * DOCK_MATCH_M) {
                return f;
            }
        }
        return -1;
    }

    static double axisX(int f) {
        return FieldPoints.FLOWER_CENTERS_IN[f][0] * FieldFrames.M_PER_IN;
    }

    static double axisY(int f) {
        return FieldPoints.FLOWER_CENTERS_IN[f][1] * FieldFrames.M_PER_IN;
    }

    static double frontRangeM(Inputs in) {
        int f = WallSensorInputs.FRONT;
        WallSensorInputs wl = in.walls;
        if (!wl.connected[f] || !wl.fresh[f] || wl.timedOut[f]) {
            return Double.NaN;
        }
        double mm = wl.raw[f];
        return mm > 0.0 && finite(mm) ? mm / 1000.0 : Double.NaN;
    }

    @Override
    public boolean following() {
        return following;
    }

    @Override
    public double headingErrorRad() {
        return headingErr;
    }

    @Override
    public double pathTurnRadPerS() {
        return 0.0;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    private static double zeroNaN(double v) {
        return finite(v) ? v : 0.0;
    }
}
