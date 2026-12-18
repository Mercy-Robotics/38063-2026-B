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
 * The TeleOp drive assists (PORT-MAP.md 6.2, 8.2, 8.3; AUTO-PLANNER.md 17; M5-PLAN.md G14, G15, G24), AUTO_SCORE,
 * AIM_ASSIST, and AUTONOMOUS (where a held assist wins over the autonomy, AUTONOMY.md 9), each running while its button
 * is held (holds, not toggles):
 * <ul>
 *   <li><b>RT, AUTO_SCORE and AUTONOMOUS: score spot</b> ({@link ShotSpots}, G14): {@link DriveToPose} to the picked or nearest
 *   usable spot and hold there; the robot keeps firing on its own.</li>
 *   <li><b>LT: element assist, the FLOWER row only</b> (G15; P1's GARDEN corner and LOADING ZONE catch come with M7):
 *   one of our two FLOWERs within {@link #FLOWER_RANGE_M} (36 in) with the nose within {@link #FLOWER_CONE_RAD}
 *   (60 deg), an empty robot (G407, count known and 0), the lift down, the shovel not switched off; the
 *   {@link DockController} docks for the shovel's pull. Releasing LT ends the pull (U1); a shovel that asks for its
 *   back-off still gets it. The live preview ({@link #ltText}) names the pick or "nothing near".</li>
 *   <li><b>D-pad down: park</b> ({@link ParkSpotChooser}, the same spots as the forced park): straight in toward the
 *   alliance wall, lift down and shovel stowed by the PARK goal.</li>
 * </ul>
 * <b>Takeover</b> (PORT-MAP.md 6.6 row 6): a hard stick push ({@link TeleOpDriveMixer.HardPush}) cancels any running
 * assist until its button is released; the driver then drives robot-centric. <b>Pose refusals</b> (AUTO-SPIN, G24):
 * every assist gives zero assist power, asks nothing, and names the reason while {@link #poseBlock} is not
 * {@link PoseBlock#NONE} (the sticks still drive). Everything is decided in step 7 from the step-5 pose; step 10's
 * {@code TeleOpDrive} only applies {@link #forward()}, {@link #left()}, {@link #turn()}. Pure, allocation-free after
 * construction.
 */
public final class Assists {
    /** The assist running. Code order is the log order: append only. */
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
        DOCK_OFF_CENTER("dock off center", "DOCK off center: line up again");

        /** Short text for line 6. */
        public final String text;
        /** The Driver Station alert. */
        public final String alert;

        Refusal(String text, String alert) {
            this.text = text;
            this.alert = alert;
        }
    }

    /** Why a pose-driven move may not run (G24). Code order is the log order: append only. */
    public enum PoseBlock { NONE, NO_POSE, TRUST_LOST, HEADING_SUSPECT, HEADING_DISAGREE, ODOM_UNRELIABLE }

    /** LT element range (36 in, PORT-MAP.md 6.2.1) [est]. */
    public static final double FLOWER_RANGE_M = 0.9144;
    /** LT nose cone (60 deg) [est]. */
    public static final double FLOWER_CONE_RAD = Math.toRadians(60.0);
    /** Score spot tolerances (m, rad) [TUNE]. */
    public static final double SPOT_TOL_M = 0.05;
    public static final double SPOT_TOL_RAD = Math.toRadians(10.0);
    /** Park assist tolerances (2 in, 10 deg; PORT-MAP.md 8.3). */
    public static final double PARK_TOL_M = 0.0508;
    public static final double PARK_TOL_RAD = Math.toRadians(10.0);
    /** Straight-in radius into a park spot (m) [TUNE]. */
    public static final double PARK_RADIUS_M = 0.30;
    /** The assists' drive power cap [TUNE]. */
    public static final double MAX_POWER = 0.8;
    /** The longest assist drive (s) [TUNE]; then it holds where it is and names the timeout. */
    public static final double DRIVE_TIMEOUT_S = 8.0;
    /** "Requested but not arrived": no 2 cm of progress in this long (s, PORT-MAP.md 6.7). */
    public static final double NOT_ARRIVED_S = Feedback.NOT_ARRIVED_S;
    /** Progress that counts (m). */
    public static final double PROGRESS_M = 0.02;

    /**
     * The pose gate of G24 (AUTO-SPIN): {@link PoseBlock#NONE} only with a seeded, used pose, trust not LOST, no path
     * block ({@code ODOM_UNRELIABLE}, {@code PINPOINT_LOST}, {@code POSE_UNTRUSTED}, {@code HEADING_SUSPECT}), the
     * Pinpoint heading not SUSPECT, and no Pinpoint and hub IMU disagreement (a TeleOp trip to the IMU heading counts
     * until a tag lock, trust LOCKED, confirms the pose).
     */
    public static PoseBlock poseBlock(RobotState s) {
        PoseState loc = s.loc;
        if (!s.poseValid || !finite(s.xM) || !finite(s.yM) || !finite(s.headingRad)) {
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

    static Refusal refusalOf(PoseBlock b) {
        switch (b) {
            case NO_POSE:
                return Refusal.NO_POSE;
            case TRUST_LOST:
                return Refusal.TRUST_LOST;
            case HEADING_SUSPECT:
                return Refusal.HEADING_SUSPECT;
            case HEADING_DISAGREE:
                return Refusal.HEADING_DISAGREE;
            case ODOM_UNRELIABLE:
                return Refusal.ODOM_UNRELIABLE;
            default:
                return Refusal.NONE;
        }
    }

    /** This loop's driver input to {@link #update}, filled in place. */
    public static final class In {
        public TeleOpMode mode = TeleOpMode.AUTO_SCORE;
        public Alliance alliance = Alliance.RED;
        /** RT held (gamepad 1). */
        public boolean rtHeld;
        /** LT held (gamepad 1). */
        public boolean ltHeld;
        /** D-pad down held (gamepad 1). */
        public boolean parkHeld;
        /** The raw left-stick magnitude (gamepad 1). */
        public double stickMagnitude;
        /** The forced park owns the drive: no assist runs and no takeover (PORT-MAP.md 6.6 row 2). */
        public boolean forcedPark;
        /** The front range (m; NaN when none this loop). */
        public double frontRangeM = Double.NaN;
        public double tS;
        public double dtS;
    }

    private final TuningView view;
    private final AccelCaps caps;
    private final DriveToPose toPose;
    private final DockController dock;
    private final ShotSpots spots;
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
        this.hardPush = new TeleOpDriveMixer.HardPush(view);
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

    /** Our two FLOWERs' axes (F): index 0 on our alliance wall, 1 on the rear (RED) or audience (BLUE) wall. */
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

    /** The nearest of our FLOWERs within range and inside the nose cone, or -1 (the LT preview, PORT-MAP.md 6.2.1). */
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

    /**
     * One loop (step 7).
     *
     * @param in the driver's input
     * @param s  last loop's state: the step-5 pose and {@code s.sup} from step 9
     */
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
        // the forced park owns the drive: nothing runs, no takeover counted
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
        // the button wanted (SCORE beats PARK beats FLOWER, PORT-MAP.md 6.6 row 3)
        Kind want = Kind.NONE;
        if (in.rtHeld && scoreMode) {
            want = Kind.SCORE_SPOT;
        } else if (in.parkHeld) {
            want = Kind.PARK;
        } else if (in.ltHeld) {
            want = Kind.FLOWER;
        }
        // a shovel backing off after LT was released keeps its back-off (U1)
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
            // a new press (or a release): start over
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
            setRefusal(refusalOf(block));
        } else if (want != Kind.NONE && kind == Kind.NONE && block == PoseBlock.NONE
                && refusalOf(PoseBlock.NONE) == Refusal.NONE && isPoseRefusal(refusal)) {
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
        if (refusal == refusalOf(block) && isPoseRefusal(refusal)) {
            refusal = Refusal.NONE;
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
            setRefusal(refusalOf(block));
            kind = Kind.NONE;
            return;
        }
        SuperState sup = s.sup;
        runS = 0.0;
        sinceProgressS = 0.0;
        bestDist = Double.POSITIVE_INFINITY;
        notArrivedSent = false;
        arrived = false;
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
                toPose.setGoal(spots.x(i), spots.y(i), spots.heading(i), Double.NaN, 0.0, SPOT_TOL_M, SPOT_TOL_RAD,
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
        // "requested but not arrived": no progress for NOT_ARRIVED_S
        if (!arrived && finite(dist)) {
            if (dist < bestDist - PROGRESS_M) {
                bestDist = dist;
                sinceProgressS = 0.0;
            } else {
                sinceProgressS += in.dtS;
                if (sinceProgressS >= NOT_ARRIVED_S && !notArrivedSent) {
                    notArrivedSent = true;
                    notArrivedEvent = true;
                }
            }
        }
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

    /** The {@link AccelCaps#liftKey} from the superstructure's lift (1 until it is zeroed and read). */
    public static double liftKey(SuperState sup) {
        return AccelCaps.liftKey(sup.liftKnown, sup.liftM, Double.NaN);
    }

    /** The shovel is out of STOW and GATE. */
    public static boolean shovelOut(SuperState sup) {
        return sup.shovel != SuperState.Shovel.STOW && sup.shovel != SuperState.Shovel.GATE
                && sup.shovel != SuperState.Shovel.TO_GATE && sup.shovel != SuperState.Shovel.FAULT;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }

    /** The assist that runs (its button held, not refused, not taken over), or {@link Kind#NONE}. */
    public Kind kind() {
        return takenOver ? Kind.NONE : kind;
    }

    /** The assist drives this loop (use {@link #forward()} and friends; zero assist power otherwise). */
    public boolean driving() {
        return driving && !takenOver && kind != Kind.NONE;
    }

    /** The driver took over with a hard push (robot-centric until the button is released). */
    public boolean takenOver() {
        return takenOver;
    }

    /** The newest refusal of the held assist ({@link Refusal#NONE} when it runs or nothing is held). */
    public Refusal refusal() {
        return refusal;
    }

    /** The FLOWER pull asks the shovel this loop: LT held, the dock running (not the back-off alone). */
    public boolean flowerPull() {
        return kind() == Kind.FLOWER && !backOffOnly && refusal == Refusal.NONE;
    }

    /** The assist arrived (settled on its spot, or docked inside the gates). */
    public boolean arrived() {
        return arrived;
    }

    /** One-loop events for {@link Feedback}. */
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

    /** The LT preview's FLOWER (0 wall, 1 rear), or -1. */
    public int ltFlower() {
        return ltFlower;
    }

    /** The Driver Station LT line text after "LT: " (no allocation). */
    public String ltText() {
        return ltFlower == 0 ? "FLOWER wall" : ltFlower == 1 ? "FLOWER rear" : "nothing near";
    }

    /** The score spot or park spot index the assist runs to (-1: none, or the fallback). */
    public int spot() {
        return spot;
    }

    /** The FLOWER the pull runs at (0 wall, 1 rear), or -1. */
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
