package org.firstinspires.ftc.fieldlab;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

/**
 * Base of every card: iterative like the TeleOp (same SDK loop floor), guard on every power, outputs zeroed on stop,
 * {@code Kinetic.loop()} last. No tunables are registered or saved.
 */
public abstract class FieldLabOpMode extends OpMode {
    /** Driver Station refresh period. */
    public static final double SCREEN_PERIOD_S = 0.2;
    /**
     * Stuck-in-{@code stop()} limit (ms, SDK default 900): cards write their files inside {@code stop()} [VERIFY the
     * FL-02 write time].
     */
    public static final int STOP_LIMIT_MS = 15_000;

    protected Devices dev;
    protected FieldLabGuard guard;
    protected FieldLabScreen screen;
    /** Every Pinpoint read goes through it (NaN, infinite, and 0,0,0 rejected). */
    protected final PinpointReadGuard reads = new PinpointReadGuard();
    /** The INIT screen's own read guard, so the card's counts start at START. */
    private final PinpointReadGuard initReads = new PinpointReadGuard();
    private long nextScreenNs;
    private boolean started;
    private boolean stopZeroed;
    private String pinpointLine = "";

    /** The OpMode name, for example "FL-01 Hub Costs" (the same text as the {@code @TeleOp} name). */
    protected abstract String card();

    /** The card's start kind. */
    protected abstract FieldLabGuard.Kind kind();

    /** The place prompt: blocks, floor, or none. */
    protected FieldLabGuard.Place place() {
        return FieldLabGuard.Place.NONE;
    }

    /** The card's own keys (button bits of {@link FieldLabGuard}); A and the stop keys need no declaring. */
    protected int keys() {
        return 0;
    }

    /** True for a card that reads the Pinpoint: INIT shows Pinpoint and IMU status. */
    protected boolean readsPinpoint() {
        return false;
    }

    /** INIT, after the devices are open. */
    protected void onInit() {
    }

    /** Every INIT loop, after the guard update. */
    protected void onInitLoop() {
    }

    /** START was pressed (the guard has begun). */
    protected void onStart() {
    }

    /** Every loop while the guard has not stopped. */
    protected abstract void onLoop(long nowNs);

    /** The card's lines on the screen (called at 5 Hz); {@code screen.clear()} has run. */
    protected void onScreen() {
    }

    /** The OpMode is stopping (outputs are already zero): write the card file here. */
    protected void onStop() {
    }

    /** The guard stopped (X, B, BACK, an undeclared button, or a check); outputs are already zero. */
    protected void onGuardStop() {
    }

    @Override
    public final void init() {
        msStuckDetectStop = STOP_LIMIT_MS;
        dev = Devices.open(hardwareMap);
        guard = new FieldLabGuard(kind(), place(), keys(), dev::zeroAll);
        screen = new FieldLabScreen(card());
        dev.zeroAll();
        if (readsPinpoint()) {
            dev.initImu();
        }
        onInit();
        refresh(System.nanoTime(), true);
    }

    @Override
    public final void init_loop() {
        long now = System.nanoTime();
        guard.update(now, FieldLabGuard.buttons(gamepad1, gamepad2));
        onInitLoop();
        refresh(now, false);
        Kinetic.loop();
    }

    @Override
    public final void start() {
        long now = System.nanoTime();
        started = true;
        guard.begin(now);
        onStart();
        refresh(now, true);
    }

    @Override
    public final void loop() {
        long now = System.nanoTime();
        boolean wasStopped = guard.stopped();
        guard.update(now, FieldLabGuard.buttons(gamepad1, gamepad2));
        if (guard.stopped()) {
            if (!wasStopped) {
                onGuardStop();
                refresh(now, true);
            }
        } else {
            onLoop(now);
            if (guard.stopped() && !wasStopped) {
                onGuardStop();
                refresh(now, true);
            }
        }
        refresh(now, false);
        Kinetic.loop();
    }

    @Override
    public final void stop() {
        if (!stopZeroed) {
            stopZeroed = true;
            if (dev != null) {
                dev.zeroAll();
            }
            if (guard != null) {
                guard.stop("OpMode stopped");
            }
            onStop();
            if (screen != null) {
                refresh(System.nanoTime(), true);
            }
        }
    }

    /** Stops the card through the guard (zero power) with a reason. */
    protected final void halt(String reason) {
        guard.stop(reason);
    }

    private void refresh(long now, boolean force) {
        if (!force && now - nextScreenNs < 0) {
            return;
        }
        nextScreenNs = now + (long) (SCREEN_PERIOD_S * 1e9);
        screen.clear();
        screen.guard(guard.statusLine());
        if (readsPinpoint() && !started) {
            pinpointLine = dev.pinpointLine(initReads);
            screen.line(pinpointLine);
            screen.line(dev.imuLine());
        }
        onScreen();
        screen.render(telemetry);
    }

    /** True once START was pressed. */
    protected final boolean started() {
        return started;
    }

    /** Elapsed seconds between two nanosecond stamps. */
    protected static double seconds(long fromNs, long toNs) {
        return (toNs - fromNs) / 1e9;
    }
}
