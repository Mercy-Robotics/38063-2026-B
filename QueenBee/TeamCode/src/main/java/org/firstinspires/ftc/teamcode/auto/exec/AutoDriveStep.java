package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.DetourLegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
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
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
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
import org.firstinspires.ftc.teamcode.nav.avoid.RuleAvoider;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The AUTO drive step: follows the shared {@link DriveGoal} the executor wrote. A {@code MODE_POSE} goal tagged
 * FLOWER_PULL near a FLOWER axis is the dock, run by {@link DockController}; every other command passes the {@link
 * LocalAvoider}.
 * <b>G409 fall hold:</b> for {@link SpillFallZone#FALL_S} after the world sees our HIVE start a TIP, the robot brakes
 * rather than drive in under the falling balls; one already there drives on, and a dock already running is left alone.
 * With no seeded pose, or pose trust LOST, the robot brakes until trust returns. Allocation-free.
 */
public final class AutoDriveStep implements DriveStep {
    /** A dock goal lies this close to a FLOWER axis (m): the pre-dock is farther, the dock nearer. */
    public static final double DOCK_MATCH_M = 0.45;
    /** Longer than the executor's own leg timeouts (s), which end a task first. */
    public static final double POSE_TIMEOUT_S = 10.0;
    /** How far ahead the fall hold looks at the commanded speed (s). */
    public static final double FALL_LOOKAHEAD_S = 0.4;

    /** No second TIP starts this soon after one (s): a swing takes about 3 s. */
    static final double TIP_AGAIN_S = 3.0;
    /** A standing partner: near (m), still (m/s), the gap kept (m), and how far ahead it is checked (s). */
    static final double PARTNER_NEAR_M = 1.5;
    static final double PARTNER_STILL_MPS = 0.1;
    static final double PARTNER_GAP_M = 0.02;
    static final double PARTNER_LOOKAHEAD_S = 0.15;

    /** The donor partner's place (m, red) beside its row, and when it leaves for its park spot (s). */
    static final double DONOR_X_M = 0.26;
    static final double DONOR_Y_M = PlannerConfig.P6_ROW_Y_M + 0.264;
    static final double DONOR_LEAVES_S = 26.0;
    /** Half a robot (m): a track this close to the donor's place is the donor. */
    private static final double HALF_ROBOT_M = 9.0 * FieldFrames.M_PER_IN;
    /** A track centered nearer a wall than any robot can stand (m) is the wall itself. */
    static final double WALL_TRACK_M = 0.2;

    /** The sidestep out from in front of the donor (m/s). */
    private static final double SIDESTEP_MPS = 0.6;
    private final WorldTable noRobots = new WorldTable();
    /** The world's robots, the phantom ones at confidence 0. */
    private final WorldTable seen = new WorldTable();
    /** The command after the slide along the donor (m/s). */
    private double slideVx;
    private double slideVy;
    private boolean donorBlue;
    private double startS = Double.NaN;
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
        if (Double.isNaN(startS) && in.match.phase == MatchInputs.Phase.RUNNING) {
            startS = ctx.tS;
        }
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
            dock.aim(axisX(axis) + world.view().flowerShiftXM(axis), axisY(axis) + world.view().flowerShiftYM(axis));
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
                // a leg that ends here brakes for the chassis lag, a corner does not: an overshoot costs more than it gains
                boolean early = goal.tolRad < StrictMath.PI;
                toPose.setGoal(gx, gy, gh, early ? gh : Double.NaN, 0.0, gTol, Math.max(goal.tolRad, 0.02), POSE_TIMEOUT_S,
                        Math.max(0.05, Math.min(1.0, gCap)));
            }
            toPose.step(s.xM, s.yM, h, s.vxMPerS, s.vyMPerS, key, dt);
            f = toPose.forward();
            l = toPose.left();
            t = toPose.turn();
            double speed = StrictMath.hypot(f, l) * AccelCaps.FULL_POWER_SPEED_MPS;
            if (goal.taskKind == TaskKind.PARK.ordinal() && goal.tolRad < StrictMath.PI && speed > DriveToPose.KS_POWER
                    * AccelCaps.FULL_POWER_SPEED_MPS) {
                double k = Math.min(1.0, stopSpeed(StrictMath.hypot(gx - s.xM, gy - s.yM),
                        StrictMath.hypot(zeroNaN(s.vxMPerS), zeroNaN(s.vyMPerS)), caps.userCap(key)) / speed);
                f *= k;
                l *= k;
            }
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
            if (!inFallZone(red, upAudBeforeTip, s.xM, s.yM, h) && inFallZone(red, upAudBeforeTip, ax, ay, h)) {
                // wait outside; the goal is kept and resumes after the window. From inside it drives on and out
                fallHold = true;
avoid.clear();
                out.setAll(0.0, 0.0, 0.0, 0.0, DriveOutputs.Source.ASSIST);
                out.brake = true;
                caps.reset(0.0, 0.0, 0.0, h);
                return;
            }
        }
if (avoider != LocalAvoider.PASS) {
    WorldView near = robots(in.match, ctx.tS, s, vx, vy, h, caps.userCap(key));
    avoider.filter(s, near, ctx.tS, slideVx, slideVy, zeroNaN(t), avoid);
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

    /**
     * What the avoider sees. In AUTO a donor is the box at its declared place until it leaves, and the tracks there and
     * on the walls are dropped; every other track counts, whatever partner was declared.
     */
    private WorldView robots(MatchInputs m, double tS, RobotState s, double vx, double vy, double h, double a) {
        slideVx = vx;
        slideVy = vy;
        WorldView v = world.view();
        if (m.opModeKind == MatchInputs.Kind.AUTO) {
            donorBlue = m.alliance == Alliance.BLUE;
            boolean donor = v.partnerPreset() == PartnerPreset.P6_DONOR && tS - startS < DONOR_LEAVES_S;
            if (donor) {
                double k = cornerScale(s, vx, a);
                slideVx = vx * k;
                slideVy = vy * k;
                slideDonor(slideVx, slideVy, s.xM, s.yM, h);
            }
            v = realRobots(v, donor);
        }
        return clearOfPartner(v, slideVx, slideVy, s.xM, s.yM, h, a) ? noRobots : v;
    }

    private double donorX() {
        return donorBlue ? FieldConfig.FIELD_SIZE_M - DONOR_X_M : DONOR_X_M;
    }

    private double donorY() {
        return donorBlue ? FieldConfig.FIELD_SIZE_M - DONOR_Y_M : DONOR_Y_M;
    }

    /** The tracks with the walls' and the donor's own at confidence 0; the indices stay, as the avoider times by index. */
    private WorldView realRobots(WorldView v, boolean donor) {
        seen.robotCount = Math.min(v.robotCount(), WorldView.MAX_ROBOTS);
        for (int i = 0; i < seen.robotCount; i++) {
            double x = v.robotXM(i);
            double y = v.robotYM(i);
            double wall = Math.min(Math.min(x, FieldConfig.FIELD_SIZE_M - x), Math.min(y, FieldConfig.FIELD_SIZE_M - y));
            boolean phantom = wall < WALL_TRACK_M
                    || donor && Math.max(Math.abs(x - donorX()), Math.abs(y - donorY()))
                    < Math.max(HALF_ROBOT_M, v.robotSigmaM(i)); // one that only coasts may still be the donor
            seen.robotX[i] = x;
            seen.robotY[i] = y;
            seen.robotVx[i] = v.robotVxMps(i);
            seen.robotVy[i] = v.robotVyMps(i);
            seen.robotRadius[i] = v.robotRadiusM(i);
            seen.robotSigma[i] = v.robotSigmaM(i);
            seen.robotKind[i] = v.robotKind(i);
            seen.robotStationaryS[i] = v.robotStationaryS(i);
            seen.robotConf[i] = phantom ? 0.0 : v.robotConf(i);
        }
        return seen;
    }

    /**
     * Toward a lane corner: the share of the command from which the robot, lag and braking included, still stops short of
     * the donor's side if it runs past the corner. A measured speed over that brakes harder.
     */
    private double cornerScale(RobotState s, double vx, double a) {
        double toward = Math.signum(donorX() - s.xM);
        if (goal.tolRad < StrictMath.PI || vx * toward <= 0.0) {
            return 1.0;
        }
        double reach = QbConfig.Size.EXTENT_FRONT_M * (Math.abs(StrictMath.cos(goal.goalHeadingRad))
                + Math.abs(StrictMath.sin(goal.goalHeadingRad)));
        double room = Math.max(0.0, Math.abs(donorX() - s.xM) - HALF_ROBOT_M - reach - PARTNER_GAP_M);
        return Math.min(1.0, stopSpeed(room, zeroNaN(s.vxMPerS) * toward, a) / (vx * toward));
    }

    /** The speed (m/s) to command so that the robot, lag included, stops within {@code room}; less when it is over that. */
    private static double stopSpeed(double room, double measured, double a) {
        double lag = DriveToPose.LAG_S;
        double most = a * (StrictMath.sqrt(lag * lag + 2.0 * room / a) - lag);
        return Math.min(most, Math.max(0.0, 2.0 * most - measured));
    }

    /** Takes out the part of the command into the donor's box, and backs out of its gap at the avoider's gentle speed. */
    private void slideDonor(double vx, double vy, double x, double y, double h) {
        double dx = donorX() - x;
        double dy = donorY() - y;
        double keep = HALF_ROBOT_M + QbConfig.Size.EXTENT_FRONT_M
                * (Math.abs(StrictMath.cos(h)) + Math.abs(StrictMath.sin(h))) + (goal.besidePartner ? 0.0 : PARTNER_GAP_M);
        if (Math.max(Math.abs(dx - vx * PARTNER_LOOKAHEAD_S), Math.abs(dy - vy * PARTNER_LOOKAHEAD_S)) >= keep) {
            return;
        }
        boolean side = Math.abs(dx) > Math.abs(dy); // it stands beside us, not ahead
        double gap = (side ? Math.abs(dx) : Math.abs(dy)) - keep;
        double most = gap >= 0.0 ? gap / PARTNER_LOOKAHEAD_S : Math.max(-RuleAvoider.HIVE_PUSH_OUT_MAX_MPS, gap * 4.0);
        if (side) {
            slideVx = Math.signum(dx) * Math.min(vx * Math.signum(dx), most);
        } else {
            slideVy = Math.signum(dy) * Math.min(vy * Math.signum(dy), most);
            double goalDy = donorY() - goal.goalYM;
            if (!goal.besidePartner && goalDy * dy < 0.0) {
                // the goal is past it: step out into the lane, or what is left of the command does not move the robot
                // no faster than the HIVE slide lets through: it takes out all of a command that would reach the frame
                double lane = donorBlue ? FieldConfig.FIELD_SIZE_M - DetourLegTimes.C_X : DetourLegTimes.C_X;
                double side1 = Math.min(SIDESTEP_MPS, Math.max(DriveToPose.KS_POWER * AccelCaps.FULL_POWER_SPEED_MPS,
                        Math.abs(lane - x) / RuleAvoider.HIVE_LOOKAHEAD_S));
                slideVx = -Math.signum(dx) * side1;
            }
        }
    }

    /**
     * Every robot near is a partner standing still, square to the field, and the move keeps our footprint off its box:
     * then it is a fixture, not traffic. The avoider's circle around a square would close the lane between the partner
     * and the HIVE, and the partner's own row of balls.
     */
    private boolean clearOfPartner(WorldView v, double vx, double vy, double x, double y, double h, double a) {
        // as far as it takes to stop; beside the partner's row the speed is low and the gap small
        double aheadX = vx * PARTNER_LOOKAHEAD_S;
        double aheadY = vy * PARTNER_LOOKAHEAD_S;
        if (!goal.besidePartner) {
            aheadX = vx * (DriveToPose.LAG_S + Math.abs(vx) / (2.0 * a));
            aheadY = vy * (DriveToPose.LAG_S + Math.abs(vy) / (2.0 * a));
        }
        double reach = QbConfig.Size.EXTENT_FRONT_M * (Math.abs(StrictMath.cos(h)) + Math.abs(StrictMath.sin(h)));
        double minGap = goal.besidePartner ? 0.0 : PARTNER_GAP_M;
        boolean any = false;
        for (int i = 0; i < v.robotCount(); i++) {
            double dx = v.robotXM(i) - x;
            double dy = v.robotYM(i) - y;
            if (StrictMath.hypot(dx, dy) > PARTNER_NEAR_M || !(v.robotConf(i) >= RuleAvoider.MIN_TRACK_CONF)) {
                continue;
            }
            if (v.robotKind(i) != TrackKind.PARTNER
                    || StrictMath.hypot(v.robotVxMps(i), v.robotVyMps(i)) > PARTNER_STILL_MPS) {
                return false;
            }
            any = true;
            double keep = v.robotRadiusM(i) / StrictMath.sqrt(2.0) + reach;
            double now = Math.max(Math.abs(dx), Math.abs(dy)) - keep;
            double next = Math.max(Math.abs(dx - aheadX), Math.abs(dy - aheadY)) - keep;
            if (next < minGap && next < now) {
                return false;
            }
        }
        return any;
    }

    /** The up side before the rising edge names the CELL that tips. */
    private void trackTip(boolean midTip, boolean upAud, double tS) {
        if (tS - tipSeenS < TIP_AGAIN_S) {
            lastMidTip = midTip; // one swing whose view flickers
            return;
        }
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
