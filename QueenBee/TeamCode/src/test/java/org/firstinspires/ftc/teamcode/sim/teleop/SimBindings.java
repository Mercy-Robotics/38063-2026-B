package org.firstinspires.ftc.teamcode.sim.teleop;

import java.util.HashMap;
import java.util.Map;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;

/**
 * Which control does a job, for {@link SimDriver} (M5-PLAN.md 8 SIM: "presses buttons and sticks only via
 * {@code GamepadIOSim} with the real Bindings"). The answers come from the robot's own table,
 * {@code config/Bindings.rowFor(OpMode, Phase, TeleOpMode, Job)} (TELEOP), so the sim driver presses exactly what a
 * driver would. {@code SimDriverTest} checks that every job the policies use resolves in the table.
 */
public final class SimBindings {
    /** What kind of control a binding is. */
    public enum Axis { BUTTON, LEFT_STICK, RIGHT_STICK_X, LEFT_TRIGGER, RIGHT_TRIGGER }

    /** One resolved row: the pad (0 = gamepad 1), the control, and the hold time a timed hold needs. */
    public static final class Binding {
        public final String job;
        public final int pad;
        public final Axis axis;
        /** The {@link GamepadInputs} bit of a button (0 for sticks and triggers). */
        public final int bit;
        /** Seconds a timed hold must be held (1 s or 0.5 s), 0 for a plain hold or press. */
        public final double holdS;
        /** A press (acts on the edge), not a hold. */
        public final boolean press;

        Binding(String job, int pad, Axis axis, int bit, double holdS, boolean press) {
            this.job = job;
            this.pad = pad;
            this.axis = axis;
            this.bit = bit;
            this.holdS = holdS;
            this.press = press;
        }

        @Override
        public String toString() {
            return job + " pad " + (pad + 1) + " " + (axis == Axis.BUTTON ? "bit " + bit : axis.name())
                    + (holdS > 0.0 ? " hold " + holdS + " s" : press ? " press" : " hold");
        }
    }

    private final boolean manualOpMode;
    private final Map<String, Binding> cache = new HashMap<>();

    /** @param manualOpMode the QB Manual TeleOp (MANUAL rows only), else QB TeleOp. */
    public SimBindings(boolean manualOpMode) {
        this.manualOpMode = manualOpMode;
    }

    /** True: the answers come from the robot's {@code config/Bindings} table (the design-table stand-in is gone). */
    public boolean real() {
        return true;
    }

    /** The PLAY row of {@code job} in TeleOp mode {@code mode} (AUTO_SCORE, AIM_ASSIST, MANUAL), or null. */
    public Binding play(String mode, String job) {
        return lookup("PLAY", mode, job);
    }

    /** The INIT row of {@code job}, or null. */
    public Binding init(String job) {
        return lookup("INIT", manualOpMode ? "MANUAL" : "AUTO_SCORE", job);
    }

    private Binding lookup(String phase, String mode, String job) {
        String key = phase + ":" + mode + ":" + job;
        if (cache.containsKey(key)) {
            return cache.get(key);
        }
        Binding b = fromTable(phase, mode, job);
        cache.put(key, b);
        return b;
    }

    private Binding fromTable(String phase, String mode, String job) {
        Bindings.Job j;
        TeleOpMode m;
        try {
            j = Bindings.Job.valueOf(job);
            m = TeleOpMode.valueOf(mode);
        } catch (IllegalArgumentException e) {
            return null;                                  // a job or mode name the table does not have
        }
        Bindings.Row row = Bindings.rowFor(manualOpMode ? Bindings.OpMode.QB_MANUAL_TELEOP : Bindings.OpMode.QB_TELEOP,
                Bindings.Phase.valueOf(phase), m, j);
        if (row == null) {
            return null;
        }
        return new Binding(job, row.pad == Bindings.Pad.TWO ? 1 : 0, axisOf(row.control.name()), row.control.bit,
                row.kind.holdS(), row.kind == Bindings.Kind.PRESS);
    }

    static Axis axisOf(String control) {
        switch (control) {
            case "LEFT_STICK":
                return Axis.LEFT_STICK;
            case "RIGHT_STICK_X":
                return Axis.RIGHT_STICK_X;
            case "LEFT_TRIGGER":
                return Axis.LEFT_TRIGGER;
            case "RIGHT_TRIGGER":
                return Axis.RIGHT_TRIGGER;
            default:
                return Axis.BUTTON;
        }
    }
}
