package org.firstinspires.ftc.teamcode.kinetic;

import android.content.Context;

import com.kinetic.Kinetic;
import com.kinetic.KineticControls;
import com.kinetic.TunableListener;
import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticNamedCommands;
import com.qualcomm.ftccommon.FtcEventLoop;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

import java.util.List;

/** Registers Queen Bee with Kinetic: once per app process, then per OpMode. Never throws. */
@PortedFrom("skeleton:kinetic/DashboardSetup.java")
public final class KineticSetup {
    /** Static on purpose: one registration per app process. */
    private static boolean done;

    /** Meters to inches. */
    private static final double IN_PER_M = 1.0 / 0.0254;

    /** Runs on Kinetic's server thread, so it only bumps a counter; {@code TuningShadow} takes the copy in the loop. */
    static final TunableListener LISTENER = (id, value) -> TuningShadow.bump();

    private KineticSetup() {
    }

    /** SDK hook: runs when the Robot Controller creates its event loop. */
    @OnCreateEventLoop
    public static void onCreateEventLoop(Context context, FtcEventLoop eventLoop) {
        once();
    }

    /** Registers Queen Bee with Kinetic once per app process; later calls do nothing. Never throws. */
    public static synchronized void once() {
        if (done) {
            return;
        }
        done = true;
        try {
            testSettings();
            Kinetic.tunables(QbTuning.class);
            Kinetic.addTunableListener(LISTENER);
            Kinetic.setFieldFrame("pedro");
            Kinetic.setRobotExtents(QbConfig.Size.EXTENT_FRONT_M * IN_PER_M, QbConfig.Size.EXTENT_REAR_M * IN_PER_M,
                    QbConfig.Size.EXTENT_LEFT_M * IN_PER_M, QbConfig.Size.EXTENT_RIGHT_M * IN_PER_M);
        } catch (Throwable ignored) {
            // Kinetic is optional: the robot runs the same without it
        }
    }

    /** The output cap and hold-to-run of Kinetic's own tests and of {@code KineticTestGuard}. */
    static void testSettings() {
        Kinetic.tuning.maxPower(QbTuning.KineticTests.MAX_POWER).requireHold(QbTuning.KineticTests.REQUIRE_HOLD);
    }

    /** Every OpMode's INIT: Kinetic's timers run on the robot's loop clock. */
    public static void forOpMode(Clock loopClock) {
        try {
            KineticCommands.setClock(clockOf(loopClock));
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    /** Every OpMode's stop: back to {@code System.nanoTime()}, and named commands are cleared. */
    public static void afterOpMode() {
        try {
            KineticCommands.setClock(null);
            KineticNamedCommands.clear();
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    /** The Controllers page labels. Null does nothing; call it on a change only (it allocates). */
    public static void controls(String opModeName, List<Bindings.Label> labels) {
        if (labels == null) {
            return;
        }
        try {
            KineticControls c = Kinetic.controls().clear().opMode(opModeName);
            for (Bindings.Label l : labels) {
                c.bind(l.gamepad, l.control, l.action).mode(l.kind);
                if (l.initOnly) {
                    c.initOnly();
                }
            }
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    /** The Controllers page labels of the AUTO's INIT picks. */
    public static void autoControls(String opModeName) {
        try {
            Kinetic.controls().clear().opMode(opModeName).driver("x", "Blue alliance").initOnly()
                    .driver("b", "Red alliance").initOnly().driver("dpad_up", "Previous auto").initOnly()
                    .driver("dpad_down", "Next auto").initOnly();
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    /** Queen Bee's clock as Kinetic's (seconds); null stays null (Kinetic's default clock). */
    static KineticClock clockOf(final Clock c) {
        if (c == null) {
            return null;
        }
        return () -> c.nowNs() * 1e-9;
    }
}
