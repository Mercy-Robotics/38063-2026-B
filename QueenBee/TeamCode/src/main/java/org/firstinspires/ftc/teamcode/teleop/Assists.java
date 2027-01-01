package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.drive.DockController;
import org.firstinspires.ftc.teamcode.drive.DriveToPose;
import org.firstinspires.ftc.teamcode.drive.TeleOpDriveMixer;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.localization.PoseState;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/**
 * The TeleOp drive assists, each running while its button is held.
 * <ul>
 * <li>RT (AUTO_SCORE and AUTONOMOUS): drive to the picked or nearest usable score spot and hold there.</li>
 * <li>LT: dock at one of our FLOWERs in range and pull; releasing it ends the pull, but a shovel that asks for its
 * back-off still gets it.</li>
 * <li>D-pad down: park, straight in toward the alliance wall.</li>
 * </ul> A hard stick push cancels the running assist until its button is released. While {@link #poseBlock} is not NONE
 * an assist gives zero power and names the reason; the sticks still drive. Decided in step 7, applied by
 * {@link TeleOpDrive} in step 10.
 */
public final class Assists {
    /** Code order is the log order: append only. */
    public enum Kind { NONE, SCORE_SPOT, FLOWER, PARK }

    /** Why the held assist does not drive. Code order is the log order: append only. */
    public enum Refusal {
        NONE("", ""),
        NO_POSE("no pose", "Position UNKNOWN: drive by hand"),
        TRUST_LOST("trust LOST", "Position LOST: drive by hand"),
        HEADING_SUSPECT("heading SUSPECT", "Heading SUSPECT: drive by hand"),
        HEADING_DISAGREE("HEADING_DISAGREE", "Pinpoint and IMU disagree: drive by hand"),
        ODOM_UNRELIABLE("ODOM_UNRELIABLE", "Odometry unreliable: drive by hand"),
        NOTHING_NEAR("nothing near", "LT: nothing near"),
        NOT_EMPTY("not empty", "FLOWER pull needs an empty robot"),
        LIFT_UP("lift up", "FLOWER pull needs the lift down"),
        SHOVEL_OFF("shovel off", "DISABLE_SHOVEL is on"),
        NO_SPOT("no spot", "No score spot in the field: check SCORE_SPOT_RANGE_M"),
        DOCK_TIMEOUT("dock timeout", "DOCK timed out: line up again"),
        DOCK_OFF_CENTER("dock off center", "DOCK off center: line up again"),
        STALLED("not moving", "Assist stopped, not moving: release and press again"),
        TIMEOUT("time limit", "Assist timed out: release and press again");

        /** For the assist line of the Driver Station. */
        public final String text;
        /** The Driver Station alert. */
        public final String alert;

        Refusal(String text, String alert) {
            this.text = text;
            this.alert = alert;
        }
    }

    /** Code order is the log order: append only. */
    public enum PoseBlock {
        NONE(Refusal.NONE),
        NO_POSE(Refusal.NO_POSE),
        TRUST_LOST(Refusal.TRUST_LOST),
        HEADING_SUSPECT(Refusal.HEADING_SUSPECT),
        HEADING_DISAGREE(Refusal.HEADING_DISAGREE),
        ODOM_UNRELIABLE(Refusal.ODOM_UNRELIABLE);

        final Refusal refusal;

        PoseBlock(Refusal refusal) {
            this.refusal = refusal;
        }
    }

    /** (est) */
    public static final double FLOWER_RANGE_M = 0.9144;
    /** Either side of the nose (est). */
    public static final double FLOWER_CONE_RAD = Math.toRadians(60.0);
    public static final double SPOT_TOL_M = 0.05;
    public static final double SPOT_TOL_RAD = Math.toRadians(10.0);
    /** 2 in */
    public static final double PARK_TOL_M = 0.0508;
    public static final double PARK_TOL_RAD = Math.toRadians(10.0);
    public static final double PARK_RADIUS_M = 0.30;
    /** The largest drive power. */
    public static final double MAX_POWER = 0.8;
    /** The longest assist drive; then it holds where it is. */
    public static final double DRIVE_TIMEOUT_S = 8.0;
    /** A drive that has not moved or turned for this long ends: it may be pushing a robot (s). */
    public static final double STALL_S = 1.0;
    /** A turn that counts as moving. */
    public static final double PROGRESS_RAD = Math.toRadians(3.0);
    /** Progress (m) that counts for NOT_ARRIVED. */
    public static final double PROGRESS_M = 0.02;

    /**
     * NONE only with a seeded, used, unblocked pose and an agreed heading. After a Pinpoint and IMU disagreement the
     * IMU heading counts once a tag lock (LOCKED) confirms the pose.
     */
    public static PoseBlock poseBlock(RobotState s) {
        PoseState loc = s.loc;
        if (!s.poseValid || !Double.isFinite(s.xM) || !Double.isFinite(s.yM) || !Double.isFinite(s.headingRad)) {
            return PoseBlock.NO_POSE;
        }
        if (loc.trust == Trust.LOST) {
            return PoseBlock.TRUST_LOST;
        }
        if (loc.headingSuspect) {
            return PoseBlock.HEADING_SUSPECT;
        }
        if (loc.headingSource == PoseState.HeadingSource.IMU && loc.trust != Trust.LOCKED) {
            return PoseBlock.HEADING_DISAGREE;
        }
        if (loc.pathBlocked) {
            switch (loc.pathBlockReason) {
                case HEADING_SUSPECT:
                    return PoseBlock.HEADING_SUSPECT;
                case HEADING_DISAGREE:
                    return PoseBlock.HEADING_DISAGREE;
                case ODOM_UNRELIABLE:
                    return PoseBlock.ODOM_UNRELIABLE;
                default:
                    return PoseBlock.TRUST_LOST;
            }
        }
        return PoseBlock.NONE;
    }

    public static final class In {
        public TeleOpMode mode = TeleOpMode.AUTO_SCORE;
        public Alliance alliance = Alliance.RED;
        public boolean rtHeld;
        public boolean ltHeld;
        public boolean parkHeld;
        /** The larger of the raw left-stick magnitude and the turn stick. */
        public double stickMagnitude;
        /** The forced park owns the drive: no assist runs. */
        public boolean forcedPark;
        /** NaN: none this loop. */
        public double frontRangeM = Double.NaN;
        public double tS;
        public double dtS;
    }

    private final TuningView view;
    private final AccelCaps caps;
    private final DriveToPose toPose;
    private final DockController dock;
    private final ShotSpots spots;
    // our up CELL's side from the world model; unset (the starting side) without one
    private boolean upKnown;
    private boolean upAudience;
    private final ParkSpotChooser chooser;
    private final TargetPicker picker;
    private final TeleOpDriveMixer.HardPush hardPush;
    private final int slotDisableShovel;
    private final double[] pose = new double[3];

    private Kind kind = Kind.NONE;
    private Kind wanted = Kind.NONE;
    private Refusal refusal = Refusal.NONE;
    private boolean driving;
    private boolean takenOver;
    private boolean arrived;
    private boolean arrivedEvent;
    private boolean startedEvent;
    private boolean refusedEvent;
    private boolean notArrivedEvent;
    private boolean backOffOnly;
    private double runS;
    private double bestDist;
    private double sinceProgressS;
    private boolean notArrivedSent;
    private double goalHeading;
    private double stallS;
    private double fromX;
    private double fromY;
    private double fromH;
    private int ltFlower = -1;
    private int flower = -1;
    private int spot = -1;
    private double fwd;
    private double left;
    private double turn;

    public Assists(TuningView view, AccelCaps caps, DriveToPose toPose, DockController dock, ShotSpots spots,
                   ParkSpotChooser chooser, TargetPicker picker) {
        this.view = view;
        this.caps = caps;
        this.toPose = toPose;
        this.dock = dock;
        this.spots = spots;
        this.chooser = chooser;
        this.picker = picker;
        this.hardPush = new TeleOpDriveMixer.HardPush();
        slotDisableShovel = view.slotOf("Pit.DISABLE_SHOVEL", 0);
    }

    /** A new OpMode. */
    public void reset() {
        stop();
        hardPush.reset();
        wanted = Kind.NONE;
        refusal = Refusal.NONE;
        ltFlower = -1;
    }

    private void stop() {
        if (kind == Kind.FLOWER) {
            dock.cancel();
        }
        toPose.cancel();
        kind = Kind.NONE;
        driving = false;
        arrived = false;
        backOffOnly = false;
        spot = -1;
        flower = -1;
    }

    /** One of our FLOWERs' axes: 0 on our alliance wall, 1 on the rear (RED) or audience (BLUE) wall. */
    public static void flowerAxis(Alliance alliance, int i, double[] out) {
        double x = i == 0 ? FieldConfig.FLOWER_RED_WALL_AXIS_X_M : FieldConfig.FLOWER_REAR_AXIS_X_M;
        double y = i == 0 ? FieldConfig.FLOWER_RED_WALL_AXIS_Y_M : FieldConfig.FLOWER_REAR_AXIS_Y_M;
        if (alliance == Alliance.BLUE) {
            out[0] = FieldFrames.SIZE_M - x;
            out[1] = FieldFrames.SIZE_M - y;
        } else {
            out[0] = x;
            out[1] = y;
        }
    }

    /** The nearest of our FLOWERs in range and inside the nose cone, or -1. */
    public int nearFlower(Alliance alliance, double x, double y, double h) {
        int best = -1;
        double bestD = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 2; i++) {
            flowerAxis(alliance, i, pose);
            double dx = pose[0] - x;
            double dy = pose[1] - y;
            double d = StrictMath.hypot(dx, dy);
            if (d > FLOWER_RANGE_M || d >= bestD) {
                continue;
            }
            double off = Math.abs(FieldFrames.wrapRad(StrictMath.atan2(dy, dx) - h));
            if (off <= FLOWER_CONE_RAD) {
                best = i;
                bestD = d;
            }
        }
        return best;
    }

    /** Whether our up CELL is on the audience side (field frame). A new press builds its spots there. */
    public void setOurUpIsAudience(boolean up) {
        upAudience = up;
        upKnown = true;
    }

    /** One loop. {@code s} holds the step-5 pose and last loop's {@code s.sup}. */
    public void update(In in, RobotState s) {
        startedEvent = false;
        arrivedEvent = false;
        refusedEvent = false;
        notArrivedEvent = false;
        fwd = 0.0;
        left = 0.0;
        turn = 0.0;
        SuperState sup = s.sup;
        PoseBlock block = poseBlock(s);
        ltFlower = block == PoseBlock.NONE ? nearFlower(in.alliance, s.xM, s.yM, s.headingRad) : -1;

        boolean autoMode = in.mode != TeleOpMode.MANUAL;
        boolean scoreMode = in.mode == TeleOpMode.AUTO_SCORE || in.mode == TeleOpMode.AUTONOMOUS;
        boolean held = autoMode && (in.rtHeld && scoreMode || in.ltHeld || in.parkHeld);
        // the forced park owns the drive: nothing runs and no takeover counts
        if (in.forcedPark || !autoMode) {
            if (kind != Kind.NONE) {
                stop();
            }
            hardPush.reset();
            takenOver = false;
            wanted = Kind.NONE;
            refusal = Refusal.NONE;
            picker.update(null, in.tS);
            return;
        }
        Kind want = Kind.NONE;
        if (in.rtHeld && scoreMode) {
            want = Kind.SCORE_SPOT;
        } else if (in.parkHeld) {
            want = Kind.PARK;
        } else if (in.ltHeld) {
            want = Kind.FLOWER;
        }
        // a shovel backing off after LT was released keeps its back-off
        boolean shovelBackingOff = kind == Kind.FLOWER && dock.active()
                && (sup.shovel == SuperState.Shovel.BACK_OFF || sup.shovel == SuperState.Shovel.HOLD);
        if (want == Kind.NONE && shovelBackingOff) {
            want = Kind.FLOWER;
            backOffOnly = true;
        } else if (want == Kind.FLOWER) {
            backOffOnly = false;
        }
        boolean wasTaken = takenOver;
        takenOver = hardPush.update(in.stickMagnitude, held || backOffOnly, in.dtS);
        if (want != wanted) {
            // Only on a new button state, so a TIP never moves the target under a held button. The spots are built for
            // RED and turned half a turn for BLUE, which swaps the audience side and the rear.
            if (upKnown) {
                spots.setAudienceUp(upAudience != (in.alliance == Alliance.BLUE));
            }
            if (kind != Kind.NONE) {
                stop();
            }
            wanted = want;
            refusal = Refusal.NONE;
            if (want != Kind.NONE) {
                start(want, in, s, block);
            }
        } else if (kind != Kind.NONE && block != PoseBlock.NONE) {
            // the pose went bad mid-run: zero assist power until it is good again
            setRefusal(block.refusal);
        } else if (want != Kind.NONE && kind == Kind.NONE && block == PoseBlock.NONE && isPoseRefusal(refusal)) {
            // the pose came back while the button stays held
            refusal = Refusal.NONE;
            start(want, in, s, block);
        }
        if (takenOver && !wasTaken && kind != Kind.NONE) {
            // the driver took over: the assist stops until its button is released
            stop();
        }
        if (kind == Kind.NONE || takenOver) {
            driving = false;
            picker.update(null, in.tS);
            return;
        }
        if (block != PoseBlock.NONE) {
            driving = false;
            picker.update(pickerKind(kind), in.tS);
            return;
        }
        drive(in, s);
        picker.update(pickerKind(kind), in.tS);
    }

    private static boolean isPoseRefusal(Refusal r) {
        return r == Refusal.NO_POSE || r == Refusal.TRUST_LOST || r == Refusal.HEADING_SUSPECT
                || r == Refusal.HEADING_DISAGREE || r == Refusal.ODOM_UNRELIABLE;
    }

    private void setRefusal(Refusal r) {
        if (r != refusal && r != Refusal.NONE) {
            refusedEvent = true;
        }
        refusal = r;
    }

    private void start(Kind want, In in, RobotState s, PoseBlock block) {
        if (block != PoseBlock.NONE) {
            setRefusal(block.refusal);
            kind = Kind.NONE;
            return;
        }
        SuperState sup = s.sup;
        runS = 0.0;
        sinceProgressS = 0.0;
        bestDist = Double.POSITIVE_INFINITY;
        notArrivedSent = false;
        arrived = false;
        stallS = 0.0;
        fromX = s.xM;
        fromY = s.yM;
        fromH = s.headingRad;
        switch (want) {
            case SCORE_SPOT: {
                spots.update(in.alliance);
                TargetPicker.Target t = picker.pickFor(TargetPicker.Kind.SCORE);
                int i = t != null && spots.usable(t.index) ? t.index : spots.nearest(s.xM, s.yM);
                if (i < 0) {
                    setRefusal(Refusal.NO_SPOT);
                    return;
                }
                spot = i;
                goalHeading = spots.heading(i);
                toPose.setGoal(spots.x(i), spots.y(i), goalHeading, Double.NaN, 0.0, SPOT_TOL_M, SPOT_TOL_RAD,
                        DRIVE_TIMEOUT_S, MAX_POWER);
                break;
            }
            case PARK: {
                TargetPicker.Target t = picker.pickFor(TargetPicker.Kind.PARK);
                double key = liftKey(sup);
                int sp = chooser.choose(in.alliance, s.xM, s.yM, s.vxMPerS, s.vyMPerS, key, sup.liftM,
                        sup.lift != SuperState.Lift.DOWN, shovelOut(sup), false, t == null ? -1 : t.index, in.tS);
                if (sp < 0) {
                    ParkSpots.fallback(in.alliance, pose);
                } else {
                    ParkSpots.pose(in.alliance, sp, chooser.headingIdx(), pose);
                }
                spot = sp;
                goalHeading = pose[2];
                toPose.setGoal(pose[0], pose[1], pose[2], ParkSpots.approachRad(in.alliance), PARK_RADIUS_M,
                        PARK_TOL_M, PARK_TOL_RAD, DRIVE_TIMEOUT_S, MAX_POWER);
                break;
            }
            case FLOWER: {
                if (!backOffOnly) {
                    TargetPicker.Target t = picker.pickFor(TargetPicker.Kind.FLOWER);
                    int f = t != null ? t.index : ltFlower;
                    if (f < 0) {
                        setRefusal(Refusal.NOTHING_NEAR);
                        return;
                    }
                    if (slotDisableShovel >= 0 && view.getBoolean(slotDisableShovel)) {
                        setRefusal(Refusal.SHOVEL_OFF);
                        return;
                    }
                    if (!sup.countKnown || sup.heldCount != 0) {
                        setRefusal(Refusal.NOT_EMPTY);
                        return;
                    }
                    if (sup.lift != SuperState.Lift.DOWN) {
                        setRefusal(Refusal.LIFT_UP);
                        return;
                    }
                    flower = f;
                    flowerAxis(in.alliance, f, pose);
                    dock.start(pose[0], pose[1]);
                }
                break;
            }
            default:
                return;
        }
        kind = want;
        startedEvent = true;
    }

    private void drive(In in, RobotState s) {
        SuperState sup = s.sup;
        double key = liftKey(sup);
        runS += in.dtS;
        double dist;
        if (kind == Kind.FLOWER) {
            boolean swept = sup.shovel == SuperState.Shovel.DOCK || sup.shovel == SuperState.Shovel.SEAT
                    || sup.shovel == SuperState.Shovel.DRAIN;
            boolean backOff = sup.shovel == SuperState.Shovel.BACK_OFF;
            double a = caps.alongRobot(key, 1.0, 0.0);
            dock.step(s.xM, s.yM, s.headingRad, s.vxMPerS, s.vyMPerS, key, in.dtS, in.frontRangeM, swept, backOff, a);
            fwd = dock.forward();
            left = dock.left();
            turn = dock.turn();
            if (dock.state() == DockController.State.REFUSED) {
                setRefusal(dock.refuse() == DockController.Refuse.OFF_CENTER ? Refusal.DOCK_OFF_CENTER
                        : dock.refuse() == DockController.Refuse.NO_POSE ? Refusal.NO_POSE : Refusal.DOCK_TIMEOUT);
                driving = false;
                return;
            }
            if (dock.docked() && !arrived) {
                arrived = true;
                arrivedEvent = true;
            }
            driving = dock.active();
            dist = dock.state() == DockController.State.APPROACH ? dock.alongM() : Double.NaN;
        } else {
            toPose.step(s.xM, s.yM, s.headingRad, s.vxMPerS, s.vyMPerS, key, in.dtS);
            fwd = toPose.forward();
            left = toPose.left();
            turn = toPose.turn();
            driving = true;
            if (toPose.done() && !arrived) {
                arrived = true;
                arrivedEvent = true;
            }
            dist = toPose.distance();
        }
        // movement, not the distance to the goal: a route around the HIVE first leads away from it
        if (StrictMath.hypot(s.xM - fromX, s.yM - fromY) >= PROGRESS_M
                || Math.abs(FieldFrames.wrapRad(s.headingRad - fromH)) >= PROGRESS_RAD) {
            fromX = s.xM;
            fromY = s.yM;
            fromH = s.headingRad;
            stallS = 0.0;
        } else {
            stallS += in.dtS;
        }
        // a FLOWER dock has its own limits past the line-up, and pushes on the FLOWER on purpose
        boolean pushing = kind == Kind.FLOWER ? dock.state() == DockController.State.LINE_UP : !onGoal(s);
        if (!pushing) {
            stallS = 0.0;
            runS = 0.0; // holding on the goal is not driving: a bump gets the whole limit again
        } else if (stallS >= STALL_S - 1e-9) {
            end(Refusal.STALLED);
            return;
        } else if (kind != Kind.FLOWER && runS >= DRIVE_TIMEOUT_S) {
            end(Refusal.TIMEOUT);
            return;
        }
        if (!arrived && Double.isFinite(dist)) {
            if (dist < bestDist - PROGRESS_M) {
                bestDist = dist;
                sinceProgressS = 0.0;
            } else {
                sinceProgressS += in.dtS;
                if (sinceProgressS >= Feedback.NOT_ARRIVED_S && !notArrivedSent) {
                    notArrivedSent = true;
                    notArrivedEvent = true;
                }
            }
        }
    }

    /** Within the drive's tolerance of its goal, where it holds. */
    private boolean onGoal(RobotState s) {
        return toPose.distance() <= (kind == Kind.PARK ? PARK_TOL_M : SPOT_TOL_M)
                && Math.abs(FieldFrames.wrapRad(goalHeading - s.headingRad))
                <= (kind == Kind.PARK ? PARK_TOL_RAD : SPOT_TOL_RAD);
    }

    /** An assist button is held, whether or not its assist still runs. */
    public boolean asked() {
        return wanted != Kind.NONE;
    }

    /** Ends the held assist: {@code wanted} stays, so only a new press starts it again. */
    private void end(Refusal r) {
        stop();
        setRefusal(r);
    }

    static TargetPicker.Kind pickerKind(Kind k) {
        switch (k) {
            case SCORE_SPOT:
                return TargetPicker.Kind.SCORE;
            case FLOWER:
                return TargetPicker.Kind.FLOWER;
            case PARK:
                return TargetPicker.Kind.PARK;
            default:
                return null;
        }
    }

    /** {@link AccelCaps#liftKey} from the superstructure's lift. */
    public static double liftKey(SuperState sup) {
        return AccelCaps.liftKey(sup.liftKnown, sup.liftM, Double.NaN);
    }

    public static boolean shovelOut(SuperState sup) {
        return sup.shovel != SuperState.Shovel.STOW && sup.shovel != SuperState.Shovel.GATE
                && sup.shovel != SuperState.Shovel.TO_GATE && sup.shovel != SuperState.Shovel.FAULT;
    }

    /** The running assist; NONE while taken over. */
    public Kind kind() {
        return takenOver ? Kind.NONE : kind;
    }

    /** The assist drives this loop. */
    public boolean driving() {
        return driving && !takenOver && kind != Kind.NONE;
    }

    /** A hard push took the drive; robot-centric until the button is released. */
    public boolean takenOver() {
        return takenOver;
    }

    /** The newest refusal of the held assist. */
    public Refusal refusal() {
        return refusal;
    }

    /** Ask the shovel for a FLOWER pull (not while only backing off). */
    public boolean flowerPull() {
        return kind() == Kind.FLOWER && !backOffOnly && refusal == Refusal.NONE;
    }

    public boolean startedEvent() {
        return startedEvent;
    }

    public boolean arrivedEvent() {
        return arrivedEvent;
    }

    public boolean refusedEvent() {
        return refusedEvent;
    }

    public boolean notArrivedEvent() {
        return notArrivedEvent;
    }

    /** The FLOWER LT would pick (0 wall, 1 rear), or -1. */
    public int ltFlower() {
        return ltFlower;
    }

    /** The Driver Station text after "LT: ". */
    public String ltText() {
        return ltFlower == 0 ? "FLOWER wall" : ltFlower == 1 ? "FLOWER rear" : "nothing near";
    }

    /** The score spot or park spot index (-1: none, or the fallback). */
    public int spot() {
        return spot;
    }

    /** The FLOWER of the running pull (0 wall, 1 rear), or -1. */
    public int flower() {
        return flower;
    }

    public DockController dock() {
        return dock;
    }

    public double forward() {
        return driving() ? fwd : 0.0;
    }

    public double left() {
        return driving() ? left : 0.0;
    }

    public double turn() {
        return driving() ? turn : 0.0;
    }
}
