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

import java.util.List;

/** Registers Queen Bee with Kinetic once per app process. Kinetic is optional, so nothing here throws. */
public final class KineticSetup {
    private static boolean done;

    private static final double IN_PER_M = 1.0 / 0.0254;

    /** Runs on Kinetic's server thread, so it only bumps a counter; {@code TuningShadow} takes the copy in the loop. */
    static final TunableListener LISTENER = (id, value) -> TuningShadow.bump();

    private KineticSetup() {
    }

    @OnCreateEventLoop
    public static void onCreateEventLoop(Context context, FtcEventLoop eventLoop) {
        once();
    }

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
        }
    }

    /** The output cap and hold-to-run of Kinetic's own tests. */
    static void testSettings() {
        Kinetic.tuning.maxPower(QbTuning.KineticTests.MAX_POWER).requireHold(QbTuning.KineticTests.REQUIRE_HOLD);
    }

    /** Kinetic's timers run on the robot's loop clock. */
    public static void forOpMode(Clock loopClock) {
        try {
            KineticCommands.setClock(clockOf(loopClock));
        } catch (Throwable ignored) {
        }
    }

    /** Back to Kinetic's default clock, with the named commands cleared. */
    public static void afterOpMode() {
        try {
            KineticCommands.setClock(null);
            KineticNamedCommands.clear();
        } catch (Throwable ignored) {
        }
    }

    /** The Controllers page labels; null does nothing. Call it on a change only (it allocates). */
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
        }
    }

    /** The Controllers page labels of the AUTO's INIT picks. */
    public static void autoControls(String opModeName) {
        try {
            Kinetic.controls().clear().opMode(opModeName).driver("x", "Blue alliance").initOnly()
                    .driver("b", "Red alliance").initOnly().driver("dpad_up", "Previous auto").initOnly()
                    .driver("dpad_down", "Next auto").initOnly();
        } catch (Throwable ignored) {
        }
    }

    /** In seconds; null stays null (Kinetic's default clock). */
    static KineticClock clockOf(final Clock c) {
        if (c == null) {
            return null;
        }
        return () -> c.nowNs() * 1e-9;
    }
}
