package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;

import java.lang.reflect.Array;
import java.lang.reflect.Field;

/**
 * Reads the superstructure's published state ({@code RobotState.sup}) for the gated match tests by a field path, plus
 * the {@link #wired()} switch ({@link SuperSimGate#WIRED}).
 *
 * <p>Paths are field names separated by dots, with an array index allowed: {@code "gateFault"}, {@code "lift"},
 * {@code "jam[1].state"}. An enum reads as its name.
 */
public final class SuperProbe {
    private final Robot robot;

    public SuperProbe(Robot robot) {
        this.robot = robot;
    }

    /** {@link SuperSimGate#WIRED}. */
    public static boolean wired() {
        return SuperSimGate.WIRED;
    }

    /** {@code RobotState.sup}. */
    public SuperState sup() {
        return robot.state().sup;
    }

    /** The value at {@code path} (see the class comment); throws with the path when a name is missing. */
    public Object get(String path) {
        Object o = sup();
        for (String part : path.split("\\.")) {
            int idx = -1;
            String name = part;
            int b = part.indexOf('[');
            if (b > 0) {
                idx = Integer.parseInt(part.substring(b + 1, part.indexOf(']')));
                name = part.substring(0, b);
            }
            try {
                Field f = o.getClass().getField(name);
                o = f.get(o);
            } catch (ReflectiveOperationException e) {
                throw new IllegalStateException("SuperState has no field " + path, e);
            }
            if (idx >= 0) {
                o = Array.get(o, idx);
            }
        }
        return o;
    }

    public boolean bool(String path) {
        return (Boolean) get(path);
    }

    public int integer(String path) {
        return ((Number) get(path)).intValue();
    }

    /** An enum field's name (or the value's text). */
    public String name(String path) {
        Object v = get(path);
        return v instanceof Enum ? ((Enum<?>) v).name() : String.valueOf(v);
    }

    /** The {@code JamMotor} index of a motor name (INTAKE 0, INDEXER 1, LIFT 2, FLYWHEEL 3, CORE A's order). */
    public static int jamIndex(String motor) {
        switch (motor) {
            case "INTAKE":
                return 0;
            case "INDEXER":
                return 1;
            case "LIFT":
                return 2;
            default:
                return 3;
        }
    }
}
