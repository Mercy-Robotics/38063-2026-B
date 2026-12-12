package org.firstinspires.ftc.teamcode.queenbee.kinetic;

import java.lang.reflect.Method;

import org.firstinspires.ftc.teamcode.queenbee.config.Controls;
import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.logic.telemetry.ControlSheet;
import org.firstinspires.ftc.teamcode.queenbee.logic.telemetry.TelemetrySink;

/**
 * Publishes to the Kinetic dashboard WITHOUT a compile-time dependency on Kinetic's library. This project does not copy
 * Kinetic's source. When the team installs the library ({@code com.kinetic}) with Kinetic's "Settings > About > Update Kinetic in
 * this project", this bridge finds {@code com.kinetic.Kinetic} by reflection and calls its public API (1.8.1):
 * {@code isCompetitionMode}, {@code loop}, {@code status}, {@code put}, {@code topic(..).role(..).meta(..).put(..)},
 * {@code odometry(..).pose(..).velocity(..).tagsInView(..).send()}, {@code mechanism(..).setpoint(..).measured(..).atTarget(..).send()},
 * {@code mark}. Without the library every call is a no-op.
 * <p>
 * Rules from research/05-kinetic-contract.md: every call returns at once in competition mode and never throws into robot code;
 * no robot behavior depends on a laptop value. If a call fails once, the bridge turns itself off.
 */
public final class KineticBridge implements TelemetrySink {
    private static final String KINETIC = "com.kinetic.Kinetic";
    private static final String KINETIC_CORE = "com.kinetic.core.KineticCore";
    /**
     * The Kinetic library version these reflection calls were last checked against (research/05-kinetic-contract.md: 1.8.1;
     * {@code tunables} and {@code controls} re-checked against the team repo's 1.8.3 copy on 2026-12-09). When the installed
     * library differs, {@link #versionMismatch()} is true and the OpModes show it: work through Kinetic's "After a Kinetic
     * update" list, then change this.
     */
    public static final String CHECKED_KINETIC_VERSION = "1.8.3";
    private static boolean registered;
    private static boolean labelsSent;

    private final Class<?> k;
    private boolean broken;
    private Method mIsComp;
    private Method mLoop;
    private Method mStatus;
    private Method mPutD;
    private Method mPutB;
    private Method mPutS;
    private Method mTopic;
    private Method mOdometry;
    private Method mMechanism;
    private Method mMark;

    private KineticBridge(Class<?> k) {
        this.k = k;
        if (k == null) {
            broken = true;
            return;
        }
        try {
            mIsComp = k.getMethod("isCompetitionMode");
            mLoop = k.getMethod("loop");
            mStatus = k.getMethod("status", String.class, String.class);
            mPutD = k.getMethod("put", String.class, double.class);
            mPutB = k.getMethod("put", String.class, boolean.class);
            mPutS = k.getMethod("put", String.class, String.class);
            mTopic = k.getMethod("topic", String.class);
            mOdometry = k.getMethod("odometry", String.class);
            mMechanism = k.getMethod("mechanism", String.class);
            mMark = k.getMethod("mark", String.class);
        } catch (Throwable t) {
            broken = true;
        }
    }

    /** A bridge to the Kinetic library if it is in the app, else a no-op bridge. */
    public static KineticBridge create() {
        Class<?> c = null;
        try {
            c = Class.forName(KINETIC);
        } catch (Throwable ignored) {
            // library not installed: no-op
        }
        return new KineticBridge(c);
    }

    /** True if the Kinetic library is in the app. */
    public boolean libraryPresent() {
        return k != null;
    }

    /**
     * One-time setup (the contract's DashboardSetup; {@code DashboardSetup.register} calls it at app start, and each OpMode INIT
     * calls it again in case that was missed): field frame, tunables for every config class (they work in competition mode
     * too), and robot size. Controller labels are sent once outside competition mode. Each call is optional and never throws.
     */
    public void setup() {
        if (k == null) {
            return;
        }
        if (!registered) {
            registered = true;
            try {
                k.getMethod("setFieldFrame", String.class).invoke(null, "pedro");
            } catch (Throwable ignored) {
                // optional
            }
            try {
                // Kinetic.tunables(Class<?>...): public static non-final fields become live tunables. The nested Shooter class
                // (with SHOT_TABLE*) feeds the Flywheel tuner and Shot table; HardwareNames feeds the Hardware name check.
                k.getMethod("tunables", Class[].class).invoke(null, (Object) new Class<?>[]{
                        QueenBeeConstants.class, Controls.class, HardwareNames.class});
            } catch (Throwable ignored) {
                // optional
            }
            try {
                k.getMethod("setRobotSize", double.class, double.class)
                        .invoke(null, QueenBeeConstants.Robot.WIDTH_IN, QueenBeeConstants.Robot.LENGTH_IN);
            } catch (Throwable ignored) {
                // optional
            }
        }
        publishControlLabels();
    }

    /** Sends the controller label maps once, outside competition mode (Kinetic.controls(name).clear().opMode(name)...). */
    private void publishControlLabels() {
        if (labelsSent || !active()) {
            return;
        }
        labelsSent = true;
        try {
            Method controls = k.getMethod("controls", String.class);
            for (ControlSheet.Sheet sheet : ControlSheet.all()) {
                Object map = controls.invoke(null, sheet.opMode);
                map = chain(map, "clear", new Class<?>[0]);
                map = chain(map, "opMode", new Class<?>[]{String.class}, sheet.opMode);
                Class<?>[] ss = {String.class, String.class};
                for (ControlSheet.Row r : sheet.rows) {
                    if (r.pad == ControlSheet.Pad.EITHER) {
                        chain(map, "driver", ss, r.control, r.action);
                        chain(map, "operator", ss, r.control, r.action);
                    } else {
                        chain(map, "driver", ss, r.control, r.action);
                        if (r.pad == ControlSheet.Pad.INIT) {
                            chain(map, "initOnly", new Class<?>[0]);
                        }
                    }
                }
            }
        } catch (Throwable ignored) {
            // the labels are optional
        }
    }

    /** The installed library's version ("" if none or unknown). */
    public String libraryVersion() {
        if (k == null) {
            return "";
        }
        try {
            Object v = Class.forName(KINETIC_CORE).getField("VERSION").get(null);
            return v == null ? "" : v.toString();
        } catch (Throwable t) {
            return "";
        }
    }

    /** True if the library is installed and its version is not the one this bridge was checked against. */
    public boolean versionMismatch() {
        String v = libraryVersion();
        return k != null && !v.isEmpty() && !CHECKED_KINETIC_VERSION.equals(v);
    }

    @Override
    public boolean active() {
        if (broken) {
            return false;
        }
        try {
            return !((Boolean) mIsComp.invoke(null));
        } catch (Throwable t) {
            broken = true;
            return false;
        }
    }

    private void call(Method m, Object... args) {
        if (broken || m == null) {
            return;
        }
        try {
            m.invoke(null, args);
        } catch (Throwable t) {
            broken = true;
        }
    }

    private static Object chain(Object target, String name, Class<?>[] types, Object... args) throws Exception {
        return target.getClass().getMethod(name, types).invoke(target, args);
    }

    @Override
    public void loop() {
        call(mLoop);
    }

    @Override
    public void status(String level, String text) {
        call(mStatus, level, text);
    }

    @Override
    public void put(String topic, double value) {
        call(mPutD, topic, value);
    }

    @Override
    public void put(String topic, boolean value) {
        call(mPutB, topic, value);
    }

    @Override
    public void put(String topic, String value) {
        call(mPutS, topic, value == null ? "" : value);
    }

    @Override
    public void putRole(String topic, String role, String metaKey, String metaValue, double value) {
        if (broken) {
            return;
        }
        try {
            Object t = mTopic.invoke(null, topic);
            t = chain(t, "role", new Class<?>[]{String.class}, role);
            if (metaKey != null) {
                t = chain(t, "meta", new Class<?>[]{String.class, String.class}, metaKey, metaValue);
            }
            chain(t, "put", new Class<?>[]{double.class}, value);
        } catch (Throwable e) {
            broken = true;
        }
    }

    @Override
    public void putRole(String topic, String role, boolean value) {
        if (broken) {
            return;
        }
        try {
            Object t = mTopic.invoke(null, topic);
            t = chain(t, "role", new Class<?>[]{String.class}, role);
            chain(t, "put", new Class<?>[]{boolean.class}, value);
        } catch (Throwable e) {
            broken = true;
        }
    }

    @Override
    public void pose(String name, double xIn, double yIn, double headingRad, double vxIn, double vyIn, double omega,
                     int tags) {
        if (broken) {
            return;
        }
        try {
            Object o = mOdometry.invoke(null, name);
            Class<?>[] ddd = {double.class, double.class, double.class};
            o = chain(o, "pose", ddd, xIn, yIn, headingRad);
            o = chain(o, "velocity", ddd, vxIn, vyIn, omega);
            o = chain(o, "tagsInView", new Class<?>[]{int.class}, tags);
            chain(o, "send", new Class<?>[0]);
        } catch (Throwable e) {
            broken = true;
        }
    }

    @Override
    public void mechanism(String name, double setpoint, double measured, boolean atTarget) {
        if (broken) {
            return;
        }
        try {
            Object m = mMechanism.invoke(null, name);
            m = chain(m, "setpoint", new Class<?>[]{double.class}, setpoint);
            m = chain(m, "measured", new Class<?>[]{double.class}, measured);
            m = chain(m, "atTarget", new Class<?>[]{boolean.class}, atTarget);
            chain(m, "send", new Class<?>[0]);
        } catch (Throwable e) {
            broken = true;
        }
    }

    @Override
    public void mark(String label) {
        call(mMark, label);
    }
}
