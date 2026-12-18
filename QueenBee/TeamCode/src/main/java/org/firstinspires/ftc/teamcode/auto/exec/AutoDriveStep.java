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
 * The AUTO drive step (step 10; AUTONOMY.md 3): follows the shared {@link DriveGoal} the executor wrote at step 7.
 * {@code MODE_POSE} and {@code MODE_PATH} drive with {@link DriveToPose} to the goal (the executor walks the HIVE detour
 * corners as successive goals); a {@code MODE_POSE} goal tagged FLOWER_PULL within {@link #DOCK_MATCH_M} of a FLOWER
 * axis is the dock, run by {@link DockController} (LINE_UP, the shovel's sweep, the straight-in approach, contact, the
 * back-off); {@code MODE_HOLD} and {@code MODE_NONE} stop with BRAKE. AUTONOMY.md 3 and 8: every command then passes
 * the {@link LocalAvoider} ({@link #setAvoidance}; default {@link LocalAvoider#PASS}; {@code AutoWiring} wires the rule
 * avoider on the world step's robot tracks): the robot-frame powers become a field velocity, the filter slows, stops,
 * yields to the partner or an unknown track, slides along the HIVE frame, or backs off, and the result goes back to
 * powers. <b>G409 fall hold:</b> when the world sees our HIVE start a TIP ({@code WorldView.midTip} rises), for
 * {@link SpillFallZone#FALL_S} the step holds still with BRAKE whenever our footprint is inside the tipping CELL's fall
 * keep-out ({@link SpillFallZone}: under the CELL that was up before the TIP) or would enter it within
 * {@link #FALL_LOOKAHEAD_S} at the commanded speed, so no leg moves through the falling balls; a dock already running
 * is left alone. The window starts at the tip the world sees (a tag latency after the ball lands), so it runs a little
 * later than the sim's window from the landing. The keep-out's size and window are placeholders [VERIFY: film a first
 * tip]. With no seeded pose or pose trust LOST the step holds still with BRAKE (AUTONOMY.md 9, the TeleOp autonomy's
 * HOLD_LOST_TRUST) until trust returns; the executor's own leg timeouts end the task. The outputs go through
 * {@link AccelCaps} and the mecanum mix. Pedro path following for the long legs is lane C's (it needs a PedroBridge
 * entry that takes a field-meter polyline; see the lane report); until then the legs are point-to-point.
 * Allocation-free.
 */
public final class AutoDriveStep implements DriveStep {
    /** A dock goal lies this close to a FLOWER axis (m): the pre-dock is farther, the dock nearer. */
    public static final double DOCK_MATCH_M = 0.45;
    /** Timeout per DriveToPose goal (s): the executor's own leg timeouts end a task first. */
    public static final double POSE_TIMEOUT_S = 10.0;
    /** The G409 fall hold looks this far ahead at the commanded speed (s). */
    public static final double FALL_LOOKAHEAD_S = 0.4;

    private final DriveGoal goal;
    private final AccelCaps caps;
    private final DriveToPose toPose;
    private final DriveToPose dockPose;
    private final DockController dock;
    private final double[] w = new double[DriveOutputs.WHEELS];
    private final TuningView view;
    private final int slotFullSpeed;
    private final AvoidResult avoid = new AvoidResult();
    private LocalAvoider avoider = LocalAvoider.PASS;
    private WorldStep world = WorldStep.NONE;
    private boolean holdLostTrust;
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
    private long fallHoldLoops;

    public AutoDriveStep(DriveGoal goal, TuningView view) {
        this.goal = goal;
        this.caps = new AccelCaps(view);
        this.toPose = new DriveToPose(caps, view);
        this.dockPose = new DriveToPose(caps, view);
        this.dock = new DockController(dockPose, view);
        this.view = view;
        this.slotFullSpeed = view == null ? -1 : view.slotOf("DriveAccel.FULL_POWER_SPEED_MPS", 0);
    }

    /**
     * The avoidance filter and the world it reads (null: {@link LocalAvoider#PASS}, an empty world). Setup only.
     */
    public void setAvoidance(LocalAvoider a, WorldStep w) {
        avoider = a != null ? a : LocalAvoider.PASS;
        world = w != null ? w : WorldStep.NONE;
    }

    /** The avoidance result of the last loop (cleared while stopped). */
    public AvoidResult avoid() {
        return avoid;
    }

    /** The last loop held still for lost pose trust. */
    public boolean holdingLostTrust() {
        return holdLostTrust;
    }

    /** The last loop held still for the G409 fall keep-out. */
    public boolean fallHolding() {
        return fallHold;
    }

    /** Loops held for the G409 fall keep-out since construction (logs, tests). */
    public long fallHoldLoops() {
        return fallHoldLoops;
    }

    /** The dock controller (the request source fills the shovel's dock facts from it). */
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
        holdLostTrust = false;
        fallHold = false;
        trackTip(world.view().midTip(), world.view().ourUpIsAudience(), ctx.tS);
        if (in.match.phase != MatchInputs.Phase.RUNNING || goal.mode == DriveGoal.MODE_NONE
                || goal.mode == DriveGoal.MODE_HOLD) {
            stop(out, h);
            return;
        }
        if (!s.poseValid || s.loc.trust == Trust.LOST) {
            // no pose-relative leg on a pose we do not trust: hold still until trust returns
            holdLostTrust = true;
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
        if (!docking && fallWindow(ctx.tS)) {
            double vFull = slotFullSpeed >= 0 ? view.getDouble(slotFullSpeed) : 1.0;
            double c = StrictMath.cos(h);
            double sn = StrictMath.sin(h);
            double fz = zeroNaN(f);
            double lz = zeroNaN(l);
            double ax = s.xM + (c * fz - sn * lz) * vFull * FALL_LOOKAHEAD_S;
            double ay = s.yM + (sn * fz + c * lz) * vFull * FALL_LOOKAHEAD_S;
            boolean red = in.match.alliance != Alliance.BLUE;
            if (inFallZone(red, upAudBeforeTip, s.xM, s.yM, h) || inFallZone(red, upAudBeforeTip, ax, ay, h)) {
                // G409: no move through the falling balls; the goal is kept and resumes after the window
                fallHold = true;
                fallHoldLoops++;
                avoid.clear();
                out.setAll(0.0, 0.0, 0.0, 0.0, DriveOutputs.Source.ASSIST);
                out.brake = true;
                caps.reset(0.0, 0.0, 0.0, h);
                return;
            }
        }
        if (avoider != LocalAvoider.PASS) {
            // AUTONOMY.md 8: robot-frame powers -> field velocity -> the filter -> powers
            double vFull = slotFullSpeed >= 0 ? view.getDouble(slotFullSpeed) : 1.0;
            double c = StrictMath.cos(h);
            double sn = StrictMath.sin(h);
            double fz = zeroNaN(f);
            double lz = zeroNaN(l);
            avoider.filter(s, world.view(), ctx.tS, (c * fz - sn * lz) * vFull, (sn * fz + c * lz) * vFull, zeroNaN(t),
                    avoid);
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

    /** Follows the world's mid-tip flag: the rising edge opens the fall window; the up side before it names the CELL. */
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
     * True when our footprint at (x, y, h) (field frame) is inside the fall keep-out of our HIVE's {@code audienceCell}
     * (the floor point under that CELL's aim point; {@link SpillFallZone} in the field frame).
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
