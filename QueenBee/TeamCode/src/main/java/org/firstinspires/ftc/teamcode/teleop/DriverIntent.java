package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/**
 * The TeleOp {@link RequestSource} (step 7): turns the {@link Bindings.Reader} jobs into {@link Requests}. Buttons are
 * holds: a released hold is simply not asked again.
 * <ul>
 * <li>The jam and reverse holds never drive, so they work in every mode and under the forced park.</li>
 * <li>From the forced park's takeover the sticks, RT, LT, D-pad down, and the picker are ignored.</li>
 * <li>In AUTONOMOUS this source keeps the INIT jobs, the rule stops, the forced park, and the holds;
 * {@code autonomy/AutonomousTeleOp} adds its own asks after it.</li>
 * </ul>
 */
public final class DriverIntent implements RequestSource {

    /** Stick limit for the INIT confirm. */
    public static final double HANDS_OFF_STICK = 0.1;
    public static final int COUNT_MAX = 4;
    /** {@link #hintEvents()} bits. */
    public static final int HINT_PARTNER_FACE = 1;
    public static final int HINT_DEFENDER = 2;

    private final Bindings.Reader reader;
    private final ModePicker modes;
    private final StartChoice start;
    private final TargetPicker picker;
    private final Assists assists;
    private final ForcedPark park;
    private final Feedback feedback;
    private final TuningView view;
    private final int slotAutonomy;
    private final Assists.In assistIn = new Assists.In();
    private int hintEvents;

    private Alliance alliance = Alliance.RED;
    private boolean allianceSet;
    private int countEntry = Requests.NO_COUNT_ENTRY;
    private boolean countByDriver;
    private boolean fieldCentric = true;
    private boolean running;
    private boolean stopped;
    private boolean headingResetEvent;
    private boolean initConfirmEvent;
    private boolean slowHeld;
    private boolean collecting;
    private double lastFullRumbleS = Double.NEGATIVE_INFINITY;

    public DriverIntent(Bindings.Reader reader, ModePicker modes, StartChoice start, TargetPicker picker,
                        Assists assists, ForcedPark park, Feedback feedback, TuningView view) {
        this.reader = reader;
        this.modes = modes;
        this.start = start;
        this.picker = picker;
        this.assists = assists;
        this.park = park;
        this.feedback = feedback;
        this.view = view;
        slotAutonomy = view.slotOf("Autonomy.ENABLED", 0);
    }

    private int pullAsk = -1;

    /** The autonomy holds the FLOWER assist for this FLOWER ({@code WorldView.FLOWER_*}); -1 lets go. */
    public void askPull(int flower) {
        pullAsk = flower;
    }

    /** A new OpMode. */
    public void reset() {
        pullAsk = -1;
        modes.reset();
        start.reset();
        picker.reset();
        assists.reset();
        park.reset();
        feedback.reset();
        alliance = Alliance.RED;
        allianceSet = false;
        countEntry = Requests.NO_COUNT_ENTRY;
        countByDriver = false;
        fieldCentric = true;
        running = false;
        stopped = false;
        headingResetEvent = false;
        initConfirmEvent = false;
        hintEvents = 0;
        lastFullRumbleS = Double.NEGATIVE_INFINITY;
    }

    @Override
    public void update(Inputs in, RobotState s, LoopContext ctx, Requests out) {
        headingResetEvent = false;
        initConfirmEvent = false;
        hintEvents = 0;
        double tS = ctx.tS;
        MatchInputs m = in.match;
        if (!allianceSet) {
            alliance = m.alliance;
        }
        Bindings.Phase phase = m.phase == MatchInputs.Phase.INIT ? Bindings.Phase.INIT : Bindings.Phase.PLAY;
        reader.update(in.gamepad, phase, modes.mode(), tS);
        out.mode = modes.mode();
        out.fireMode = modes.mode().fireMode();
        // the count entry goes out in INIT only: after START the machines own the count
        if (m.phase == MatchInputs.Phase.STOPPED) {
            stopped = true;
            out.setDefault(Goal.IDLE);
            out.ask(Goal.IDLE, Requests.Source.RULE);
            out.holdFire = true;
            return;
        }
        if (m.phase == MatchInputs.Phase.INIT) {
            init(in, s, tS, out);
            return;
        }
        if (!running) {
            running = true;
            park.start(tS);
        }
        play(in, s, ctx, out);
    }

    private void init(Inputs in, RobotState s, double tS, Requests out) {
        out.setDefault(Goal.IDLE);
        if (reader.pressed(Bindings.Job.ALLIANCE_RED)) {
            alliance = Alliance.RED;
            allianceSet = true;
        }
        if (reader.pressed(Bindings.Job.ALLIANCE_BLUE)) {
            alliance = Alliance.BLUE;
            allianceSet = true;
        }
        if (reader.pressed(Bindings.Job.START_POSE_NEXT)) {
            start.next();
        }
        if (reader.fired(Bindings.Job.FLOWER_CHECK)) {
            TuningShadow.toggleFlowerCheck();
        }
        TeleOpMode before = modes.mode();
        if (reader.fired(Bindings.Job.MODE_AUTO_SCORE)) {
            modes.pickInInit(TeleOpMode.AUTO_SCORE);
        }
        if (reader.fired(Bindings.Job.MODE_AIM_ASSIST)) {
            modes.pickInInit(TeleOpMode.AIM_ASSIST);
        }
        if (reader.fired(Bindings.Job.MODE_MANUAL)) {
            modes.pickInInit(TeleOpMode.MANUAL);
        }
        if (reader.fired(Bindings.Job.MODE_AUTONOMOUS) && autonomyEnabled()) {
            modes.pickInInit(TeleOpMode.AUTONOMOUS);
        }
        if (modes.mode() != before) {
            feedback.cue(Feedback.modeCue(modes.mode()), Feedback.PAD1, tS);
        }
        // AUTO's hand-off stands until the driver enters a count, which starts from it
        if (!countByDriver) {
            countEntry = in.match.heldCount;
        }
        if (reader.pressed(Bindings.Job.COUNT_UP)) {
            countEntry = Math.min(COUNT_MAX, (countEntry < 0 ? 0 : countEntry) + 1);
            countByDriver = true;
        }
        if (reader.pressed(Bindings.Job.COUNT_DOWN)) {
            countEntry = Math.max(0, (countEntry < 0 ? 0 : countEntry) - 1);
            countByDriver = true;
        }
        out.countEntry = countEntry;
        out.mode = modes.mode();
        out.fireMode = modes.mode().fireMode();
        if (reader.fired(Bindings.Job.INIT_CONFIRM) && handsOff(in)) {
            out.initConfirm = true;
            initConfirmEvent = true;
            feedback.cue(Feedback.Cue.DONE, Feedback.PAD1, tS);
        }
    }

    /** No stick pushed and nothing but RS pressed on gamepad 1. */
    private boolean handsOff(Inputs in) {
        double[] lx = in.gamepad.leftX;
        double[] ly = in.gamepad.leftY;
        double[] ry = in.gamepad.rightY;
        double[] rx = in.gamepad.rightX;
        return Math.abs(lx[0]) < HANDS_OFF_STICK && Math.abs(ly[0]) < HANDS_OFF_STICK
                && Math.abs(rx[0]) < HANDS_OFF_STICK && Math.abs(ry[0]) < HANDS_OFF_STICK
                && !reader.anyDown(0, Bindings.Control.RIGHT_STICK_BUTTON);
    }

    private void play(Inputs in, RobotState s, LoopContext ctx, Requests out) {
        double tS = ctx.tS;
        SuperState sup = s.sup;
        TeleOpMode mode = modes.mode();
        boolean outCut = park.outputsCut(tS);
        boolean intakeCut = park.intakeCut(tS);
        // the cancel comes before the update it stops
        if (reader.fired(Bindings.Job.CANCEL_FORCED_PARK)
                && park.cancel(tS)) {
            feedback.cue(Feedback.Cue.PARK_CANCELLED, Feedback.BOTH, tS);
        }
        TargetPicker.Target pick = picker.pickFor(TargetPicker.Kind.PARK);
        park.update(s, alliance, pick == null ? -1 : pick.index, Assists.poseBlock(s) == Assists.PoseBlock.NONE, tS,
                ctx.dtS);
        boolean forced = park.active();
        parkCues(tS);

        if (!forced) {
            if (reader.fired(Bindings.Job.TO_MANUAL)) {
                modes.toManual();
            } else if (reader.fired(Bindings.Job.BACK_FROM_MANUAL)) {
                modes.back();
            }
        }
        if (modes.takeChanged()) {
            mode = modes.mode();
            feedback.cue(Feedback.modeCue(mode), Feedback.PAD1, tS);
            assists.reset();
        }
        out.mode = mode;
        out.fireMode = mode.fireMode();
        if (reader.pressed(Bindings.Job.DRIVE_FRAME)) {
            fieldCentric = !fieldCentric;
            feedback.cue(fieldCentric ? Feedback.Cue.FIELD_CENTRIC : Feedback.Cue.ROBOT_CENTRIC, Feedback.PAD1, tS);
        }
        // gamepad 2
        if (!forced) {
            if (reader.pressed(Bindings.Job.PICK_PREVIOUS)) {
                picker.previous(tS);
            }
            if (reader.pressed(Bindings.Job.PICK_NEXT)) {
                picker.next(tS);
            }
        }
        if (picker.takeChanged()) {
            feedback.cue(Feedback.Cue.PICK, Feedback.PAD2, tS);
        }

        assistIn.mode = mode;
        assistIn.alliance = alliance;
        assistIn.rtHeld = reader.down(Bindings.Job.SCORE_ASSIST);
        assistIn.flowerAsk = mode == TeleOpMode.AUTONOMOUS ? pullAsk : -1;
        assistIn.ltHeld = reader.down(Bindings.Job.ELEMENT_ASSIST) || assistIn.flowerAsk >= 0;
        assistIn.parkHeld = reader.down(Bindings.Job.PARK);
        assistIn.stickMagnitude = StrictMath.hypot(reader.driveForward(), reader.driveLeft());
        assistIn.forcedPark = forced || outCut;
        assistIn.frontRangeM = frontRangeM(in);
        assistIn.tS = tS;
        assistIn.dtS = ctx.dtS;
        assists.update(assistIn, s);
        assistCues(tS);
        if (reader.fired(Bindings.Job.HEADING_RESET) && assists.kind() == Assists.Kind.NONE && !forced) {
            headingResetEvent = true;
            feedback.cue(Feedback.Cue.DONE, Feedback.PAD1, tS);
        }

        if (mode == TeleOpMode.MANUAL) {
            out.setDefault(Goal.MANUAL);
        } else {
            out.setDefault(sup.heldCount > 0 || !sup.countKnown ? Goal.HOLD : Goal.IDLE);
        }
        out.targetPick = picker.pickIndex();

        // the end of TeleOp (G404): a rule stop beats everything
        if (outCut) {
            out.ask(Goal.IDLE, Requests.Source.RULE);
            out.holdFire = true;
            slowHeld = false;
            collecting = false;
            return;
        }

        // the holds that never drive, under the forced park too
        boolean jamIdx = reader.down(Bindings.Job.INDEXER_BACK) && !intakeCut;
        boolean jamFly = reader.down(Bindings.Job.FLYWHEEL_BACK);
        boolean roller = reader.down(Bindings.Job.ROLLER_BACK) && !intakeCut;
        boolean gentle = reader.down(Bindings.Job.GENTLE_REVERSE) && !intakeCut;
        out.jamIndexer = jamIdx;
        out.jamFlywheel = jamFly;
        out.reverseRoller = roller;
        out.gentleReverse = gentle;
        askIf(jamIdx, Goal.EJECT_INDEXER, out);
        askIf(jamFly, Goal.EJECT_FLYWHEEL, out);
        askIf(roller, Goal.EJECT_ROLLER, out);
        askIf(gentle, Goal.GENTLE_REVERSE, out);
        out.holdFire = reader.down(Bindings.Job.HOLD_FIRE) || intakeCut;
        slowHeld = reader.down(Bindings.Job.SLOW);
        collecting = false;

        if (forced) {
            out.ask(Goal.PARK, Requests.Source.FORCED_PARK);
            out.parkedAtSpot = park.parked();
            // parked with balls aboard, the automatic modes shoot them off; the end cuts above stop it by 0:00
            if (out.parkedAtSpot && (mode == TeleOpMode.AUTO_SCORE || mode == TeleOpMode.AUTONOMOUS)) {
                out.fireAsked = true;
                out.fireMode = FireMode.AUTO_SCORE;
            }
            return;
        }
        if (reader.down(Bindings.Job.COLLECT) && !intakeCut) {
            collecting = true;
            out.ask(Goal.COLLECT, Requests.Source.DRIVER);
            fullRumble(sup, tS);
        }
        if (mode == TeleOpMode.MANUAL) {
            manual(out);
            return;
        }
        // the autonomy decides every shot but RT's
        if (mode == TeleOpMode.AUTONOMOUS) {
            hints();
            if (reader.down(Bindings.Job.SCORE_ASSIST)) {
                out.fireAsked = true;
                out.fireMode = FireMode.AUTO_SCORE;
                out.ask(Goal.SCORE, Requests.Source.ASSIST);
            }
        }
        if (mode == TeleOpMode.AUTO_SCORE) {
            out.fireAsked = true;
            out.fireMode = FireMode.AUTO_SCORE;
            if (reader.down(Bindings.Job.SCORE_ASSIST)) {
                out.ask(Goal.SCORE, Requests.Source.ASSIST);
            }
        } else if (mode == TeleOpMode.AIM_ASSIST && reader.down(Bindings.Job.FIRE)) {
            out.fireAsked = true;
            out.fireMode = FireMode.AIM_ASSIST;
            out.ask(Goal.SCORE, Requests.Source.DRIVER);
        }
        if (reader.down(Bindings.Job.HAND_SHOT)) {
            out.fireAsked = true;
            out.fireMode = FireMode.HAND_SHOT;
            out.ask(Goal.SCORE, Requests.Source.DRIVER);
        }
        if (assists.flowerPull()) {
            out.shovel = Requests.ShovelAsk.FLOWER_PULL;
            out.ask(Goal.FLOWER, Requests.Source.ASSIST);
        }
        if (reader.down(Bindings.Job.PARK)) {
            out.ask(Goal.PARK, Requests.Source.ASSIST);
        }
    }

    private static void askIf(boolean held, Goal goal, Requests out) {
        if (held) {
            out.ask(goal, Requests.Source.DRIVER);
        }
    }

    private void manual(Requests out) {
        if (reader.down(Bindings.Job.FIRE_PRESET)) {
            out.fireAsked = true;
            out.fireMode = FireMode.MANUAL;
            out.ask(Goal.SCORE, Requests.Source.DRIVER);
        }
        if (reader.pressed(Bindings.Job.PRESET_FARTHER)) {
            out.presetStep += 1;
        }
        if (reader.pressed(Bindings.Job.PRESET_NEARER)) {
            out.presetStep -= 1;
        }
        if (reader.pressed(Bindings.Job.PRESET_RESET)) {
            out.presetReset = true;
        }
        out.liftUpHold = reader.down(Bindings.Job.LIFT_UP);
        if (reader.down(Bindings.Job.SHOVEL_BY_HAND)) {
            out.shovel = Requests.ShovelAsk.MANUAL_HAND;
            out.sweepClearByDriver = true;
            out.ask(Goal.FLOWER, Requests.Source.DRIVER);
        }
    }

    private int hint(Bindings.Job job, int bit) {
        return reader.pressed(job) ? bit : 0;
    }

    private void hints() {
        hintEvents = hint(Bindings.Job.HINT_PARTNER_FACE, HINT_PARTNER_FACE)
                | hint(Bindings.Job.HINT_DEFENDER, HINT_DEFENDER);
        if (hintEvents != 0) {
            feedback.cue(Feedback.Cue.PICK, Feedback.PAD2, assistIn.tS);
        }
    }

    /** The AUTONOMOUS mode is offered in INIT. */
    public boolean autonomyEnabled() {
        return slotAutonomy >= 0 && view.getBoolean(slotAutonomy);
    }

    /** This loop's gamepad 2 intent taps, {@code HINT_*} bits (AUTONOMOUS only). */
    public int hintEvents() {
        return hintEvents;
    }

    /** G407: COLLECT held while full rumbles once a second. */
    private void fullRumble(SuperState sup, double tS) {
        if (sup.countKnown && sup.heldCount >= COUNT_MAX && tS - lastFullRumbleS >= 1.0) {
            lastFullRumbleS = tS;
            feedback.cue(Feedback.Cue.FULL, Feedback.PAD1, tS);
        }
    }

    private void cueIf(boolean event, Feedback.Cue cue, int pads, double tS) {
        if (event) {
            feedback.cue(cue, pads, tS);
        }
    }

    private void parkCues(double tS) {
        cueIf(park.endgameEvent(), Feedback.Cue.COUNTDOWN, Feedback.BOTH, tS);
        cueIf(park.parkNowEvent(), Feedback.Cue.PARK_NOW, Feedback.BOTH, tS);
        cueIf(park.takeoverEvent(), Feedback.Cue.TAKEOVER, Feedback.BOTH, tS);
        cueIf(park.parkedEvent(), Feedback.Cue.PARKED, Feedback.PAD1, tS);
    }

    private void assistCues(double tS) {
        cueIf(assists.startedEvent(), Feedback.Cue.STARTED, Feedback.PAD1, tS);
        cueIf(assists.arrivedEvent(), Feedback.Cue.ARRIVED, Feedback.PAD1, tS);
        cueIf(assists.notArrivedEvent(), Feedback.Cue.NOT_ARRIVED, Feedback.PAD1, tS);
        cueIf(assists.refusedEvent(), Feedback.Cue.REFUSED, Feedback.PAD1, tS);
    }

    /** The front range (m), or NaN without a fresh reading. */
    private static double frontRangeM(Inputs in) {
        int f = WallSensorInputs.FRONT;
        WallSensorInputs w = in.walls;
        if (!w.connected[f] || !w.fresh[f] || w.timedOut[f]) {
            return Double.NaN;
        }
        double mm = w.raw[f];
        return mm > 0.0 && Double.isFinite(mm) ? mm / 1000.0 : Double.NaN;
    }

    public Bindings.Reader reader() {
        return reader;
    }

    public Alliance alliance() {
        return alliance;
    }

    public TeleOpMode mode() {
        return modes.mode();
    }

    public boolean fieldCentric() {
        return fieldCentric;
    }

    public boolean slowHeld() {
        return slowHeld;
    }

    /** COLLECT asked this loop (halves the turn). */
    public boolean collecting() {
        return collecting;
    }

    /** The driver's frame is reset to the robot's heading this loop. */
    public boolean headingResetEvent() {
        return headingResetEvent;
    }

    public boolean initConfirmEvent() {
        return initConfirmEvent;
    }

    public boolean stopped() {
        return stopped;
    }

    public int countEntry() {
        return countEntry;
    }

    public ModePicker modes() {
        return modes;
    }

    public StartChoice startChoice() {
        return start;
    }

    public TargetPicker picker() {
        return picker;
    }

    public Assists assists() {
        return assists;
    }

    public ForcedPark forcedPark() {
        return park;
    }

    public Feedback feedback() {
        return feedback;
    }
}
