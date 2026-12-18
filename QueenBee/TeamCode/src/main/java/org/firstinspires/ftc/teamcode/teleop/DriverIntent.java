package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.Bindings;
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
 * The TeleOp {@link RequestSource} (step 7; PORT-MAP.md 6.2, 6.3, 6.6): {@link Bindings.Reader} rows to
 * {@link Requests}, holds not toggles (a released hold is simply not asked again).
 * <ul>
 *   <li><b>INIT</b> (PORT-MAP.md 6.3): alliance (D-pad left and right), the start choice (RT), the mode
 *   ({@code TeleOp.MODE_HOLD_S} holds: Y, X, LB), the ball count (D-pad up and down), and the INIT confirm (RS held
 *   {@code TeleOp.INIT_CONFIRM_HOLD_S} with hands off: the turret zero and the still-only gyro zero, AUTO-SPIN; the
 *   gyro guard itself waits for a still second). The goal is IDLE.</li>
 *   <li><b>PLAY, every mode</b>: RB COLLECT; Y, B, A, X the jam and reverse holds (they never drive, so they work even
 *   under the forced park); LB slow drive and Menu field/robot (read by {@link TeleOpDrive}); View 0.5 s the heading
 *   reset; gamepad 2 View {@code TeleOp.PARK_CANCEL_HOLD_S} cancels the forced park (U2a).</li>
 *   <li><b>AUTO_SCORE</b>: the robot fires on its own ({@code fireAsked} every loop, {@link FireMode#AUTO_SCORE}); RT is
 *   the score spot assist. <b>AIM_ASSIST</b>: RT fires. Both: LT the FLOWER pull, D-pad up the hand shot, D-pad down
 *   the park assist, D-pad left HOLD FIRE, RS 1 s to MANUAL, gamepad 2 LB and RB the target picker.</li>
 *   <li><b>MANUAL</b>: RT the preset shot, LT the shovel by hand (FLOWER only, G17 sweep check by the driver), D-pad
 *   presets, D-pad right lift up, RS 1 s back. Default goal MANUAL.</li>
 *   <li><b>AUTONOMOUS</b> (AUTONOMY.md 9; offered in INIT by RB held 1 s only when {@code Autonomy.ENABLED}): this source
 *   keeps the INIT jobs, the rule stops, the forced park, the jam holds, COLLECT, and the assist holds (RT the score
 *   spot with its fire, LT, D-pad down, HOLD FIRE, the hand shot); the autonomy ({@code autonomy/AutonomousTeleOp})
 *   adds its own asks after it and decides when to fire. Gamepad 2's four intent taps are reported as
 *   {@link #hintEvents()}.</li>
 *   <li><b>The forced park</b> ({@link ForcedPark}): from its takeover it asks PARK from FORCED_PARK, and the sticks,
 *   RT, LT, D-pad down, and the picker are ignored; the rule stops, the jam and reverse holds, and HOLD FIRE still act.
 *   From 0:00.6 no COLLECT and no indexer or roller reverse, fire held; from 0:00.3 an IDLE rule stop.</li>
 * </ul>
 * Allocation-free after construction.
 */
public final class DriverIntent implements RequestSource {
    /** Hands off for the INIT confirm: sticks inside this (PORT-MAP.md 6.3). */
    public static final double HANDS_OFF_STICK = 0.1;
    /** The INIT count entry's range. */
    public static final int COUNT_MAX = 4;
    /** {@link #hintEvents()} bits (AUTONOMY.md 9, decision AU-2). */
    public static final int HINT_PARTNER_FLOWER = 1;
    public static final int HINT_PARTNER_FACE = 2;
    public static final int HINT_DEFENDER = 4;
    public static final int HINT_FLOWER_TAKEN = 8;

    private final Bindings.Reader reader;
    private final ModePicker modes;
    private final StartChoice start;
    private final TargetPicker picker;
    private final Assists assists;
    private final ForcedPark park;
    private final Feedback feedback;
    private final TuningView view;
    private final int slotModeHold;
    private final int slotCancelHold;
    private final int slotConfirmHold;
    private final int slotAutonomy;
    private final Assists.In assistIn = new Assists.In();
    private int hintEvents;

    private Alliance alliance = Alliance.RED;
    private boolean allianceSet;
    private int countEntry = Requests.NO_COUNT_ENTRY;
    private boolean fieldCentric = true;
    private boolean running;
    private boolean stopped;
    // one-loop events (TeleOpDrive and the screen read them)
    private boolean headingResetEvent;
    private boolean initConfirmEvent;
    private boolean startEvent;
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
        slotModeHold = view.slotOf("TeleOp.MODE_HOLD_S", 0);
        slotCancelHold = view.slotOf("TeleOp.PARK_CANCEL_HOLD_S", 0);
        slotConfirmHold = view.slotOf("TeleOp.INIT_CONFIRM_HOLD_S", 0);
        slotAutonomy = view.slotOf("Autonomy.ENABLED", 0);
    }

    private double tuned(int s, double fallback) {
        return s >= 0 ? view.getDouble(s) : fallback;
    }

    /** A new OpMode. */
    public void reset() {
        modes.reset();
        start.reset();
        picker.reset();
        assists.reset();
        park.reset();
        feedback.reset();
        alliance = Alliance.RED;
        allianceSet = false;
        countEntry = Requests.NO_COUNT_ENTRY;
        fieldCentric = true;
        running = false;
        stopped = false;
        headingResetEvent = false;
        initConfirmEvent = false;
        startEvent = false;
        hintEvents = 0;
        lastFullRumbleS = Double.NEGATIVE_INFINITY;
    }

    @Override
    public void update(Inputs in, RobotState s, LoopContext ctx, Requests out) {
        headingResetEvent = false;
        initConfirmEvent = false;
        startEvent = false;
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
        // the count entry goes out in INIT only (init() below): after START the machines own the count (M5 review fix)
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
            startEvent = true;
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
        double hold = tuned(slotModeHold, Bindings.LONG_HOLD_S);
        TeleOpMode before = modes.mode();
        if (reader.fired(Bindings.Job.MODE_AUTO_SCORE, hold)) {
            modes.pickInInit(TeleOpMode.AUTO_SCORE);
        }
        if (reader.fired(Bindings.Job.MODE_AIM_ASSIST, hold)) {
            modes.pickInInit(TeleOpMode.AIM_ASSIST);
        }
        if (reader.fired(Bindings.Job.MODE_MANUAL, hold)) {
            modes.pickInInit(TeleOpMode.MANUAL);
        }
        if (reader.fired(Bindings.Job.MODE_AUTONOMOUS, hold) && autonomyEnabled()) {
            modes.pickInInit(TeleOpMode.AUTONOMOUS);
        }
        if (modes.mode() != before) {
            feedback.cue(Feedback.modeCue(modes.mode()), Feedback.PAD1, tS);
        }
        if (reader.pressed(Bindings.Job.COUNT_UP)) {
            countEntry = Math.min(COUNT_MAX, (countEntry < 0 ? 0 : countEntry) + 1);
        }
        if (reader.pressed(Bindings.Job.COUNT_DOWN)) {
            countEntry = Math.max(0, (countEntry < 0 ? 0 : countEntry) - 1);
        }
        out.countEntry = countEntry;
        out.mode = modes.mode();
        out.fireMode = modes.mode().fireMode();
        if (reader.fired(Bindings.Job.INIT_CONFIRM, tuned(slotConfirmHold, Bindings.LONG_HOLD_S)) && handsOff(in)) {
            out.initConfirm = true;
            initConfirmEvent = true;
            feedback.cue(Feedback.Cue.DONE, Feedback.PAD1, tS);
        }
    }

    /** Hands off for the INIT confirm: no stick pushed and nothing but RS pressed on gamepad 1. */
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
        // the forced park's cancel (U2a) before its update
        if (reader.fired(Bindings.Job.CANCEL_FORCED_PARK, tuned(slotCancelHold, Bindings.LONG_HOLD_S))
                && park.cancel(tS)) {
            feedback.cue(Feedback.Cue.PARK_CANCELLED, Feedback.BOTH, tS);
        }
        TargetPicker.Target pick = picker.pickFor(TargetPicker.Kind.PARK);
        park.update(s, alliance, pick == null ? -1 : pick.index, Assists.poseBlock(s) == Assists.PoseBlock.NONE, tS,
                ctx.dtS);
        boolean forced = park.active();
        parkCues(tS);

        // the mode holds (not under the forced park)
        double hold = tuned(slotModeHold, Bindings.LONG_HOLD_S);
        if (!forced) {
            if (reader.fired(Bindings.Job.TO_MANUAL, hold)) {
                modes.toManual();
            } else if (reader.fired(Bindings.Job.BACK_FROM_MANUAL, hold)) {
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
        // the picker (gamepad 2), not under the forced park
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

        // the assists
        assistIn.mode = mode;
        assistIn.alliance = alliance;
        assistIn.rtHeld = reader.down(Bindings.Job.SCORE_ASSIST);
        assistIn.ltHeld = reader.down(Bindings.Job.ELEMENT_ASSIST);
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

        // the default goal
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

        // the holds that never drive: always (the forced park included)
        boolean jamIdx = reader.down(Bindings.Job.INDEXER_BACK) && !intakeCut;
        boolean jamFly = reader.down(Bindings.Job.FLYWHEEL_BACK);
        boolean roller = reader.down(Bindings.Job.ROLLER_BACK) && !intakeCut;
        boolean gentle = reader.down(Bindings.Job.GENTLE_REVERSE) && !intakeCut;
        out.jamIndexer = jamIdx;
        out.jamFlywheel = jamFly;
        out.reverseRoller = roller;
        out.gentleReverse = gentle;
        if (jamIdx) {
            out.ask(Goal.EJECT_INDEXER, Requests.Source.DRIVER);
        }
        if (jamFly) {
            out.ask(Goal.EJECT_FLYWHEEL, Requests.Source.DRIVER);
        }
        if (roller) {
            out.ask(Goal.EJECT_ROLLER, Requests.Source.DRIVER);
        }
        if (gentle) {
            out.ask(Goal.GENTLE_REVERSE, Requests.Source.DRIVER);
        }
        out.holdFire = reader.down(Bindings.Job.HOLD_FIRE) || intakeCut;
        slowHeld = reader.down(Bindings.Job.SLOW);
        collecting = false;

        if (forced) {
            out.ask(Goal.PARK, Requests.Source.FORCED_PARK);
            out.parkedAtSpot = park.parked();
            return;
        }
        // COLLECT (RB) in every mode
        if (reader.down(Bindings.Job.COLLECT) && !intakeCut) {
            collecting = true;
            out.ask(Goal.COLLECT, Requests.Source.DRIVER);
            fullRumble(sup, tS);
        }
        if (mode == TeleOpMode.MANUAL) {
            manual(sup, out);
            return;
        }
        // AUTONOMOUS: RT is the score spot with its fire; the autonomy decides every other shot
        if (mode == TeleOpMode.AUTONOMOUS) {
            hints();
            if (reader.down(Bindings.Job.SCORE_ASSIST)) {
                out.fireAsked = true;
                out.fireMode = FireMode.AUTO_SCORE;
                out.ask(Goal.SCORE, Requests.Source.ASSIST);
            }
        }
        // AUTO_SCORE and AIM_ASSIST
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

    private void manual(SuperState sup, Requests out) {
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

    /** The gamepad 2 intent taps of this loop (AUTONOMOUS only). */
    private void hints() {
        if (reader.pressed(Bindings.Job.HINT_PARTNER_FLOWER)) {
            hintEvents |= HINT_PARTNER_FLOWER;
        }
        if (reader.pressed(Bindings.Job.HINT_PARTNER_FACE)) {
            hintEvents |= HINT_PARTNER_FACE;
        }
        if (reader.pressed(Bindings.Job.HINT_DEFENDER)) {
            hintEvents |= HINT_DEFENDER;
        }
        if (reader.pressed(Bindings.Job.HINT_FLOWER_TAKEN)) {
            hintEvents |= HINT_FLOWER_TAKEN;
        }
        if (hintEvents != 0) {
            feedback.cue(Feedback.Cue.PICK, Feedback.PAD2, assistIn.tS);
        }
    }

    /** The AUTONOMOUS mode is offered in INIT ({@code Autonomy.ENABLED}, off by default). */
    public boolean autonomyEnabled() {
        return slotAutonomy >= 0 && view.getBoolean(slotAutonomy);
    }

    /** The gamepad 2 intent taps of this loop, {@code HINT_*} bits (0 outside AUTONOMOUS). */
    public int hintEvents() {
        return hintEvents;
    }

    /** G407: COLLECT held while full gives one long rumble a second. */
    private void fullRumble(SuperState sup, double tS) {
        if (sup.countKnown && sup.heldCount >= COUNT_MAX && tS - lastFullRumbleS >= 1.0) {
            lastFullRumbleS = tS;
            feedback.cue(Feedback.Cue.FULL, Feedback.PAD1, tS);
        }
    }

    private void parkCues(double tS) {
        if (park.endgameEvent()) {
            feedback.cue(Feedback.Cue.COUNTDOWN, Feedback.BOTH, tS);
        }
        if (park.parkNowEvent()) {
            feedback.cue(Feedback.Cue.PARK_NOW, Feedback.BOTH, tS);
        }
        if (park.takeoverEvent()) {
            feedback.cue(Feedback.Cue.TAKEOVER, Feedback.BOTH, tS);
        }
        if (park.parkedEvent()) {
            feedback.cue(Feedback.Cue.PARKED, Feedback.PAD1, tS);
        }
    }

    private void assistCues(double tS) {
        if (assists.startedEvent()) {
            feedback.cue(Feedback.Cue.STARTED, Feedback.PAD1, tS);
        }
        if (assists.arrivedEvent()) {
            feedback.cue(Feedback.Cue.ARRIVED, Feedback.PAD1, tS);
        }
        if (assists.notArrivedEvent()) {
            feedback.cue(Feedback.Cue.NOT_ARRIVED, Feedback.PAD1, tS);
        }
        if (assists.refusedEvent()) {
            feedback.cue(Feedback.Cue.REFUSED, Feedback.PAD1, tS);
        }
    }

    /** The front range (m) when fresh this loop (the REV 2 m reads mm), else NaN. */
    private static double frontRangeM(Inputs in) {
        int f = WallSensorInputs.FRONT;
        WallSensorInputs w = in.walls;
        if (!w.connected[f] || !w.fresh[f] || w.timedOut[f]) {
            return Double.NaN;
        }
        double mm = w.raw[f];
        return mm > 0.0 && !Double.isNaN(mm) && !Double.isInfinite(mm) ? mm / 1000.0 : Double.NaN;
    }

    // ---- read by TeleOpDrive, the screen, and the program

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

    /** LB held this loop (slow drive). */
    public boolean slowHeld() {
        return slowHeld;
    }

    /** COLLECT asked this loop (the turn is halved). */
    public boolean collecting() {
        return collecting;
    }

    /** View held 0.5 s this loop: the driver's frame is reset to the robot's heading. */
    public boolean headingResetEvent() {
        return headingResetEvent;
    }

    /** The INIT confirm fired this loop. */
    public boolean initConfirmEvent() {
        return initConfirmEvent;
    }

    /** PLAY started this loop. */
    public boolean startEvent() {
        return startEvent;
    }

    public boolean running() {
        return running;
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
