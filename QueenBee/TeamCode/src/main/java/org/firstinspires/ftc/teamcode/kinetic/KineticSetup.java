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

/**
 * Kinetic setup once per app process (KINETIC-PLAN.md 5). Calls the public {@code com.kinetic} API directly (no reflection;
 * the skeleton's {@code KineticBridge} is gone). Kinetic's own SDK hooks start its server; this class only registers Queen
 * Bee's pieces. Never throws into the app: every Kinetic call is already no-throw, and this class adds a catch-all.
 * <p>
 * M0: registers {@link QbTuning} as the one tunables class (CONFIG-GEN.md 10.2), so saved values apply before any OpMode
 * reads them; sets the Pedro field frame and the robot extents (front, rear, left, right, in) from the generated
 * {@link QbConfig} start box (CONFIG-GEN.md 2). M1: registers {@link #LISTENER} (a dashboard edit only bumps
 * {@link TuningShadow}'s counter; the copy is taken at loop step 3, M1-PLAN.md G15), and the per-OpMode clock pair
 * {@link #forOpMode} and {@link #afterOpMode}, called from {@link KineticPortLive}. M5: {@link #controls} declares the
 * controller labels of {@code Bindings.labels(mode)} at INIT and on a mode change only. Pin de5542d: {@link #testSettings}
 * sets the output cap and hold-to-run of Kinetic's own tests from {@link QbTuning.KineticTests} (KINETIC-PLAN.md 0.6).
 */
@PortedFrom("skeleton:kinetic/DashboardSetup.java")
public final class KineticSetup {
    /** App-process latch: true once {@link #once()} ran. Static on purpose (listed in the mutable-statics allowlist). */
    private static boolean done;

    /** Meters to inches. */
    private static final double IN_PER_M = 1.0 / 0.0254;

    /**
     * The tunable listener: runs on Kinetic's server thread, so it only bumps an atomic counter (KINETIC-PLAN.md 8.3).
     * KINETIC-GAP G23: remove when a Kinetic pin applies tunable changes at a loop boundary with a sequence number (the
     * listener half of {@code TuningShadow}; KINETIC-PLAN.md 25).
     */
    static final TunableListener LISTENER = new TunableListener() {
        @Override
        public void onTunableChanged(String id, Object value) {
            TuningShadow.bump();
        }
    };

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

    /**
     * The settings of Kinetic's test runner (Drive Tuning, Mechanism Tuning; not the Device Tester) and of
     * {@code KineticTestGuard}: the output cap {@link QbTuning.KineticTests#MAX_POWER} and hold-to-run
     * {@link QbTuning.KineticTests#REQUIRE_HOLD}. Runs from {@link #once()}, at event-loop creation, so they apply before
     * any Kinetic test OpMode runs. Never throws (both calls are no-throw).
     */
    static void testSettings() {
        Kinetic.tuning.maxPower(QbTuning.KineticTests.MAX_POWER).requireHold(QbTuning.KineticTests.REQUIRE_HOLD);
    }

    /**
     * Every OpMode's INIT: every Kinetic timer (commands, {@code waitSeconds}, the 3-argument mechanism update) runs on
     * the robot's loop clock, also on the robot (KINETIC-PLAN.md 5, item 5 of its Kinetic answers). Never throws.
     */
    public static void forOpMode(Clock loopClock) {
        try {
            KineticCommands.setClock(clockOf(loopClock));
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    /** Every OpMode's stop: library OpModes go back to {@code System.nanoTime()}; named commands are cleared. */
    public static void afterOpMode() {
        try {
            KineticCommands.setClock(null);
            KineticNamedCommands.clear();
        } catch (Throwable ignored) {
            // Kinetic is optional
        }
    }

    /**
     * The Controllers page labels of the current TeleOp mode ({@code Bindings.labels}; M5-PLAN.md 7 step 4): replaces
     * the default map's bindings. Called at INIT and on a mode change only (it allocates). Null does nothing. Never throws.
     */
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

    /** Queen Bee's clock as Kinetic's (seconds); null stays null (Kinetic's default clock). */
    static KineticClock clockOf(final Clock c) {
        if (c == null) {
            return null;
        }
        return new KineticClock() {
            @Override
            public double nowS() {
                return c.nowNs() * 1e-9;
            }
        };
    }
}
