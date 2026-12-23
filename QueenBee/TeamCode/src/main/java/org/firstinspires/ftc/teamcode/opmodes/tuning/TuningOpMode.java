package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.kinetic.Kinetic;
import com.kinetic.KineticTestGuard;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.hardware.HardwareParts;
import org.firstinspires.ftc.teamcode.io.hardware.MatchSource;
import org.firstinspires.ftc.teamcode.kinetic.KineticPortLive;

/**
 * The shell of the mechanism tuning programs in {@code check}. {@link KineticTestGuard} owns the start and the stop: A
 * arms a run, and X, B, BACK, an undeclared button, a stall, or the time limit ends it with every output off. Refused in
 * competition mode. Only the outputs a subclass writes are ever sent.
 */
abstract class TuningOpMode extends OpMode implements MatchSource {
    private static final double RUN_LIMIT_S = 120.0;

    final KineticPortLive kinetic = new KineticPortLive(false);
    final TuningShadow view = new TuningShadow();
    final Inputs in = new Inputs();
    final Outputs out = new Outputs();
    HardwareParts parts;
    KineticTestGuard guard;
    /** This loop's time and measured dt (s). */
    double tS;
    double dtS;

    private MatchInputs.Phase phase = MatchInputs.Phase.INIT;
    private long loops;
    /** The A press that armed the run is not a program key: wait until every button is up. */
    private boolean waitRelease;

    /** Builds the program. */
    abstract void setUp();

    abstract KineticTestGuard newGuard();

    /** The program's keys ({@link GamepadInputs} bits). */
    abstract int declaredKeys();

    abstract void read();

    /** INIT and between runs: nothing moves. */
    void idle() {
    }

    /** One armed loop: the program into {@link #out}. */
    abstract void step();

    /** Sends {@link #out} to this program's devices. */
    abstract void write();

    abstract void stopProgram();

    /** The power applied last loop and the measured speed, in the guard's units. */
    abstract double power();

    abstract double speed();

    abstract String status();

    @Override
    public final void init() {
        kinetic.setupOnce();
        kinetic.forOpMode(MonotonicClock.INSTANCE);
        parts = HardwareParts.create(hardwareMap, gamepad1, gamepad2, this);
        setUp();
        guard = newGuard().exemptKeys(guardKeys(declaredKeys())).timeLimit(RUN_LIMIT_S);
        out.safeDefaults();
        tS = MonotonicClock.INSTANCE.nowNs() * 1e-9;
    }

    @Override
    public final void init_loop() {
        readAll();
        idle();
        show();
    }

    @Override
    public final void start() {
        phase = MatchInputs.Phase.RUNNING;
    }

    @Override
    public final void loop() {
        readAll();
        out.safeDefaults();
        if (guard.armed() && !guard.mustStop(gamepad1, gamepad2, power(), speed())) {
            waitRelease &= (in.gamepad.buttons[0] | in.gamepad.buttons[1]) != 0;
            if (!waitRelease) {
                step();
            }
        } else {
            stopProgram();
            idle();
            if (guard.confirmed(gamepad1, gamepad2)) {
                waitRelease = guard.arm();
            }
        }
        write();
        parts.slowWrites().beginLoop();
        parts.slowWrites().runOne();
        show();
    }

    @Override
    public final void stop() {
        phase = MatchInputs.Phase.STOPPED;
        if (guard != null) { // null: INIT failed part way
            stopProgram();
            out.safeDefaults();
            out.safeMechanisms();
            write();
            guard.disarm();
        }
        if (parts != null) {
            parts.close();
        }
        kinetic.afterOpMode();
    }

    private void readAll() {
        double now = MonotonicClock.INSTANCE.nowNs() * 1e-9;
        dtS = now - tS;
        tS = now;
        parts.hub().beginLoop(loops++, tS);
        parts.hub().updateInputs(in.hub);
        parts.gamepads().updateInputs(in.gamepad);
        view.diff(in.tuning);
        read();
    }

    private void show() {
        telemetry.addLine(status());
        telemetry.addLine(guard.armed() ? "RUNNING: X, B, or BACK stops" : guard.reason());
        if (!guard.armed()) {
            telemetry.addLine(phase == MatchInputs.Phase.INIT ? "Press START" : "Stand clear, then press A to arm");
        }
        telemetry.update();
        Kinetic.loop();
    }

    /** Queen Bee's button bits as the guard's. */
    static int guardKeys(int keys) {
        int[][] map = {{GamepadInputs.A, KineticTestGuard.A}, {GamepadInputs.Y, KineticTestGuard.Y},
            {GamepadInputs.LEFT_BUMPER, KineticTestGuard.LEFT_BUMPER},
            {GamepadInputs.RIGHT_BUMPER, KineticTestGuard.RIGHT_BUMPER},
            {GamepadInputs.DPAD_UP, KineticTestGuard.DPAD_UP}, {GamepadInputs.DPAD_DOWN, KineticTestGuard.DPAD_DOWN},
            {GamepadInputs.DPAD_LEFT, KineticTestGuard.DPAD_LEFT},
            {GamepadInputs.DPAD_RIGHT, KineticTestGuard.DPAD_RIGHT}};
        int bits = KineticTestGuard.A;
        for (int[] m : map) {
            bits |= (keys & m[0]) != 0 ? m[1] : 0;
        }
        return bits;
    }

    @Override
    public MatchInputs.Phase phase() {
        return phase;
    }

    @Override
    public boolean started() {
        return phase != MatchInputs.Phase.INIT;
    }

    @Override
    public boolean stopRequested() {
        return phase == MatchInputs.Phase.STOPPED;
    }

    @Override
    public MatchInputs.Kind kind() {
        return MatchInputs.Kind.TUNING;
    }
}
