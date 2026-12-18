package org.firstinspires.ftc.teamcode.teleop;

import java.util.List;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.drive.DockController;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.DriveToPose;
import org.firstinspires.ftc.teamcode.drive.TeleOpDriveMixer;
import org.firstinspires.ftc.teamcode.io.GamepadOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.LedOutputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.subsystems.LedPattern;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/**
 * The pure TeleOp program behind the {@code QbTeleOp} and {@code QbManualTeleOp} shells (M5-PLAN.md 6 TELEOP, step 7):
 * it builds and owns the TeleOp parts, so a shell (or a test) only wires them into {@code Robot}:
 * <ul>
 *   <li>{@link #requestSource()}: step 7, {@link DriverIntent} (with {@link Assists}, {@link ForcedPark}, the pickers);</li>
 *   <li>{@link #driveStep()}: step 10, {@link TeleOpDrive};</li>
 *   <li>{@link #outputs}: after step 9, the rumble ({@link Feedback}) and the LED ({@link Leds}); both allowed in INIT;</li>
 *   <li>the Driver Station text: {@code telemetry/DsScreen} reads this program (5 Hz);</li>
 *   <li>{@link #startAllowed}: START is refused on a FATAL Robot Check finding (ARCHITECTURE.md 12);</li>
 *   <li>{@link #labels()}: the Kinetic controls overlay of the current mode ({@link Bindings#labels});</li>
 *   <li>{@link #fillDock}: before step 9, the FLOWER dock facts the shovel machine reads (M5 INTEGRATE).</li>
 * </ul>
 * No hardware, no SDK class: it runs the same on the robot, in SIM, and in a unit test. Allocation-free after
 * construction except {@link #labels()} (called on a mode change only).
 */
public final class TeleOpProgram {
    /**
     * The FLOWER drain must end at least this long before the forced park's start to run at the takeover (s; AUTO-PLANNER.md
     * 12.3: after SEAT the drain finishes only if it fits) [est: two stage waits plus the sweep in].
     */
    public static final double DRAIN_FIT_S = 2.0;
    /** The last 20 s "go park" LED runs this long (s, PORT-MAP.md 6.7). */
    public static final double GO_PARK_S = 5.0;
    /** "Go park" starts with this much TeleOp left (s). */
    public static final double GO_PARK_LEFT_S = 20.0;

    private final Bindings.OpMode opMode;
    private final TuningView view;
    private final AccelCaps caps;
    private final TargetPicker picker;
    private final ShotSpots spots;
    private final ParkTimer timer;
    private final ParkSpotChooser chooser;
    private final Assists assists;
    private final ForcedPark park;
    private final Feedback feedback = new Feedback();
    private final Leds leds;
    private final DriverIntent intent;
    private final TeleOpDrive drive;
    private final int slotEndgameCue;
    private TeleOpMode labelsMode;
    private boolean fatal;

    public TeleOpProgram(Bindings.OpMode opMode, TuningView view) {
        this.opMode = opMode;
        this.view = view;
        caps = new AccelCaps(view);
        picker = new TargetPicker(view);
        spots = new ShotSpots(view);
        timer = new ParkTimer(view, caps);
        chooser = new ParkSpotChooser(timer);
        // AUTONOMY.md 7: every assist drive and the forced park route around the HIVE frame (G417)
        assists = new Assists(view, caps, new DriveToPose(caps, view).useDetour(true),
                new DockController(new DriveToPose(caps, view).useDetour(true), view), spots, chooser, picker);
        park = new ForcedPark(view, timer, new ParkSpotChooser(timer), new DriveToPose(caps, view).useDetour(true));
        leds = new Leds(view);
        intent = new DriverIntent(new Bindings.Reader(opMode, view),
                new ModePicker(opMode == Bindings.OpMode.QB_MANUAL_TELEOP), new StartChoice(), picker, assists, park,
                feedback, view);
        drive = new TeleOpDrive(intent, new TeleOpDriveMixer(view), caps, view);
        slotEndgameCue = view.slotOf("Assist.ENDGAME_CUE_S", 0);
    }

    /** START was refused on a FATAL finding (the LED shows it). */
    public boolean fatal() {
        return fatal;
    }

    /** A new OpMode: every part back to its start. */
    public void reset() {
        intent.reset();
        drive.reset();
        fatal = false;
        labelsMode = null;
    }

    public RequestSource requestSource() {
        return intent;
    }

    public DriveStep driveStep() {
        return drive;
    }

    public DriverIntent intent() {
        return intent;
    }

    public TeleOpDrive drive() {
        return drive;
    }

    public Bindings.OpMode opMode() {
        return opMode;
    }

    /** START is allowed unless Robot Check found a FATAL problem (ARCHITECTURE.md 12). */
    public boolean startAllowed(HealthReport report) {
        fatal = report != null && report.hasFatal();
        return !fatal;
    }

    /** The Kinetic controls overlay for the current mode; null when it has not changed since the last call. */
    public List<Bindings.Label> labels() {
        TeleOpMode m = intent.mode();
        if (m == labelsMode) {
            return null;
        }
        labelsMode = m;
        return Bindings.labels(opMode, m);
    }

    /** After step 9: the rumble and the LED from this loop's state. */
    public void outputs(Inputs in, RobotState s, LoopContext ctx, GamepadOutputs pads, LedOutputs led) {
        double tS = ctx.tS;
        SuperState sup = s.sup;
        // rumble from the superstructure's events
        int r = sup.rumbleFlags;
        if ((r & SuperState.RUMBLE_FAULT) != 0) {
            feedback.cue(Feedback.Cue.FAULT, Feedback.BOTH, tS);
        } else if ((r & SuperState.RUMBLE_REFUSED) != 0) {
            feedback.cue(Feedback.Cue.REFUSED, Feedback.PAD1, tS);
        } else if ((r & SuperState.RUMBLE_FIRED) != 0) {
            feedback.cue(Feedback.Cue.FIRED, Feedback.PAD1, tS);
        }
        feedback.update(tS, pads);
        // the LED (PORT-MAP.md 6.7)
        LedPattern.In li = leds.in();
        li.clear();
        li.alliance = intent.alliance();
        li.loopError = s.sticksOnly || fatal || (sup.ledFlags & SuperState.LED_FAULT) != 0;
        li.ehLost = sup.ehLost || (sup.ledFlags & SuperState.LED_EH_LOST) != 0;
        li.turretZeroInvalid = (sup.ledFlags & SuperState.LED_ZERO_INVALID) != 0;
        li.firing = (sup.ledFlags & SuperState.LED_FIRING) != 0;
        li.shotReady = (sup.ledFlags & SuperState.LED_SHOT_READY) != 0;
        li.scoreRefused = (sup.ledFlags & SuperState.LED_SCORE_REFUSED) != 0;
        li.flower = (sup.ledFlags & SuperState.LED_FLOWER) != 0 || intent.assists().kind() == Assists.Kind.FLOWER;
        li.collecting = (sup.ledFlags & SuperState.LED_COLLECTING) != 0;
        li.positionUnknown = Assists.poseBlock(s) != Assists.PoseBlock.NONE;
        ForcedPark p = intent.forcedPark();
        double end = p.teleEndS();
        if (in.match.phase == MatchInputs.Phase.RUNNING && !Double.isNaN(end)) {
            double left = end - tS;
            double cue = slotEndgameCue >= 0 ? view.getDouble(slotEndgameCue) : LedPattern.ENDGAME_CUE_S;
            li.endgameCue = left <= ForcedPark.ENDGAME_LEFT_S && left > ForcedPark.ENDGAME_LEFT_S - cue;
            li.endgameLate = left <= ForcedPark.ENDGAME_LEFT_S - cue;
            li.goPark = left <= GO_PARK_LEFT_S && left > GO_PARK_LEFT_S - GO_PARK_S;
            li.parkNow = p.state() == ForcedPark.State.CUE || p.state() == ForcedPark.State.UNAVAILABLE;
            li.parked = p.parked();
            li.parkDriving = p.state() == ForcedPark.State.TAKEOVER || p.state() == ForcedPark.State.DRIVING
                    || p.state() == ForcedPark.State.RETARGET || intent.assists().kind() == Assists.Kind.PARK;
        }
        leds.write(tS, led);
    }

    /**
     * Before step 9: what the LT dock knows about the FLOWER this loop, for the shovel machine's gates (deploy standoff,
     * dock lateral and yaw gates, the forced park's drain fit). The webcam facts (FLOWER stack, NECTAR on the column, the
     * sweep check, the abort) stay at their fail-closed defaults until the webcam detector exists (M5-PLAN.md G17).
     */
    public void fillDock(RobotState s, double tS, Superstructure.DockFacts f) {
        Assists a = intent.assists();
        DockController d = a.dock();
        boolean flower = a.kind() == Assists.Kind.FLOWER && a.flower() >= 0;
        f.atFlowerTarget = flower;
        boolean measured = flower && d.active() && !Double.isNaN(d.alongM());
        f.beyondDockM = measured ? d.alongM() - d.depthM() : Double.NaN;
        f.docked = flower && d.docked();
        f.lateralOffsetM = flower ? d.lateralM() : Double.NaN;
        f.yawErrRad = flower ? d.yawRad() : Double.NaN;
        double fs = intent.forcedPark().forcedStartS();
        f.drainFitsBeforePark = Double.isNaN(fs) || fs - tS >= DRAIN_FIT_S;
    }

    public Feedback feedback() {
        return feedback;
    }

    public Leds leds() {
        return leds;
    }

    public ShotSpots shotSpots() {
        return spots;
    }
}
