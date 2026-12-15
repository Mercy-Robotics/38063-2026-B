package org.firstinspires.ftc.fieldlab;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

/**
 * The base of every FieldLab card: an iterative {@code OpMode} like Queen Bee's TeleOp (M2-PLAN.md G19), so the SDK's
 * per-loop floor is the one Queen Bee sees. It owns the {@link FieldLabGuard} (every card goes through it), the
 * {@link FieldLabScreen} (every screen starts with "FIELDLAB, NOT FOR MATCHES"), and the {@link Devices}; it reads
 * both gamepads into the guard in INIT and in every loop, zeroes every output when the guard stops and when the OpMode stops,
 * refreshes the screen at {@link #SCREEN_PERIOD_S} (5 Hz), and calls {@code Kinetic.loop()} last. No tunables: FieldLab
 * registers none and never saves any (TEST-PLAN.md 8.1, Kinetic K8).
 * <p>
 * A card fills {@link #card()}, {@link #kind()}, {@link #place()}, {@link #keys()}, and the hooks; it never writes a
 * power without {@link FieldLabGuard#clamp(double)}.
 */
public abstract class FieldLabOpMode extends OpMode {
    /** Driver Station refresh period (5 Hz, TEST-PLAN.md 8.4 FL-02). */
    public static final double SCREEN_PERIOD_S = 0.2;
    /**
     * The SDK's stuck-in-{@code stop()} limit for a FieldLab card, ms (the SDK default is 900 ms). A card stopped from
     * the Driver Station writes its file inside {@code stop()} (FL-02 up to 200,000 rows after joining its two side
     * threads; FL-15 after its writer's last fsync), which can take longer than 900 ms on the hub. FieldLab is a
     * measuring app, not match code, so it raises the limit instead of following Queen Bee's non-blocking
     * {@code stop()} rule (ARCHITECTURE.md 11.1); deviation recorded in docs/m2/M2-REPORT.md "Review fixes". Every
     * join in a card's stop path stays well under it [VERIFY the FL-02 write time at the first session].
     */
    public static final int STOP_LIMIT_MS = 15_000;

    protected Devices dev;
    protected FieldLabGuard guard;
    protected FieldLabScreen screen;
    /** Every Pinpoint read of the card goes through it (AUTO-SPIN lesson: NaN, infinite, and 0,0,0 rejected). */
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

    /**
     * True for a card that reads the Pinpoint: the IMU is initialized in INIT, and the INIT screen shows the Pinpoint
     * status and firmware and the IMU status (AUTO-SPIN lesson: gyro status in INIT).
     */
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
