package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.GamepadOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.LedOutputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.superstructure.Requests;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

/**
 * A loop for the TeleOp program without {@code Robot} (tests only): step 7 ({@link DriverIntent}) into
 * {@link RobotState#requests}, step 10 ({@link TeleOpDrive}), then the rumble and LED outputs. The superstructure is not
 * run: a test sets {@link RobotState#sup} by hand (what step 9 would have written).
 */
public final class TeleOpRig {
    public static final double DT = 0.02;

    public final TestView view;
    public final TeleOpProgram prog;
    public final Inputs in = new Inputs();
    public final RobotState s = new RobotState();
    public final LoopContext ctx = new LoopContext();
    public final DriveOutputs drive = new DriveOutputs();
    public final GamepadOutputs pads = new GamepadOutputs();
    public final LedOutputs led = new LedOutputs();

    public TeleOpRig() {
        this(Bindings.OpMode.QB_TELEOP, new TestView());
    }

    public TeleOpRig(Bindings.OpMode opMode, TestView view) {
        this.view = view;
        prog = new TeleOpProgram(opMode, view);
        prog.reset();
        in.match.phase = MatchInputs.Phase.INIT;
        in.match.opModeKind = MatchInputs.Kind.TELEOP;
        in.gamepad.connected[0] = true;
        in.gamepad.connected[1] = true;
        s.tuning = view;
        // an empty robot, everything down and stowed, a known pose in the middle of the field
        SuperState sup = s.sup;
        sup.countKnown = true;
        sup.heldCount = 0;
        sup.lift = SuperState.Lift.DOWN;
        sup.liftKnown = true;
        sup.liftM = 0.0;
        sup.shovel = SuperState.Shovel.STOW;
        pose(1.8288, 1.8288, 0.0);
        // one idle INIT loop: a button already down on the first loop is not a press (EdgeButton)
        step();
    }

    /** A trusted pose at rest. */
    public TeleOpRig pose(double x, double y, double h) {
        s.xM = x;
        s.yM = y;
        s.headingRad = h;
        s.vxMPerS = 0.0;
        s.vyMPerS = 0.0;
        s.omegaRadPerS = 0.0;
        s.poseValid = true;
        s.poseTrusted = true;
        s.loc.trust = Trust.LOCKED;
        s.loc.headingSuspect = false;
        s.loc.pathBlocked = false;
        s.loc.fixAgeS = 0.5;
        return this;
    }

    public TeleOpRig play() {
        in.match.phase = MatchInputs.Phase.RUNNING;
        in.match.started = true;
        return this;
    }

    /** One loop of {@link #DT}. */
    public Requests step() {
        return step(DT);
    }

    public Requests step(double dt) {
        ctx.tS += dt;
        ctx.dtS = dt;
        ctx.dtCappedS = dt;
        ctx.loopIndex++;
        s.requests.clear();
        prog.requestSource().update(in, s, ctx, s.requests);
        prog.driveStep().step(in, s, ctx, drive);
        prog.outputs(in, s, ctx, pads, led);
        return s.requests;
    }

    /** Loops for {@code seconds}; returns the last loop's requests. */
    public Requests run(double seconds) {
        int n = (int) Math.round(seconds / DT);
        Requests r = s.requests;
        for (int i = 0; i < n; i++) {
            r = step();
        }
        return r;
    }

    /** Loops until the loop time reaches {@code tS}. */
    public Requests runTo(double tS) {
        Requests r = s.requests;
        while (ctx.tS + DT <= tS + 1e-9) {
            r = step();
        }
        return r;
    }

    public TeleOpRig hold(int pad, int button) {
        in.gamepad.buttons[pad] |= button;
        return this;
    }

    public TeleOpRig release(int pad, int button) {
        in.gamepad.buttons[pad] &= ~button;
        return this;
    }

    public TeleOpRig releaseAll() {
        in.gamepad.buttons[0] = 0;
        in.gamepad.buttons[1] = 0;
        in.gamepad.leftTrigger[0] = 0;
        in.gamepad.rightTrigger[0] = 0;
        in.gamepad.leftTrigger[1] = 0;
        in.gamepad.rightTrigger[1] = 0;
        return sticks(0, 0, 0);
    }

    public TeleOpRig rt(double v) {
        in.gamepad.rightTrigger[0] = v;
        return this;
    }

    public TeleOpRig lt(double v) {
        in.gamepad.leftTrigger[0] = v;
        return this;
    }

    /** Gamepad 1 sticks: forward (+ up), left (+ left), turn counter-clockwise (+ left). */
    public TeleOpRig sticks(double fwd, double left, double turnCcw) {
        in.gamepad.leftY[0] = -fwd;
        in.gamepad.leftX[0] = -left;
        in.gamepad.rightX[0] = -turnCcw;
        return this;
    }

    public DriverIntent intent() {
        return prog.intent();
    }

    /** The largest wheel power magnitude of the last loop. */
    public double maxPower() {
        double m = 0.0;
        for (int i = 0; i < DriveOutputs.WHEELS; i++) {
            m = Math.max(m, Math.abs(drive.power(i)));
        }
        return m;
    }
}
