package org.firstinspires.ftc.teamcode.core;

/**
 * Wraps each loop step so an exception never leaves the loop. It counts the fault, raises one alert per step, and names
 * the safe action that {@code Robot} applies.
 */
public final class PhaseGuard {
    /** What the caller does when a step throws. */
    public enum SafeAction {
        /** The capped {@code dt} is 0: nothing integrates over an unknown time. */
        ZERO_DT,
        /** Zero drive and safe mechanisms for this loop. */
        SAFE_ALL,
        /** The recorder is off for the rest of the OpMode. */
        LOGGING_OFF,
        /** The pose holds its last value and is not trusted. */
        POSE_HOLD,
        SAFE_MECHANISMS,
        /** Zero drive this loop, then sticks-only for the rest of the OpMode. */
        STICKS_ONLY,
        /** The rest of this loop's writes are skipped. */
        SKIP_WRITES,
        /** Off for the rest of the OpMode. */
        PUBLISH_OFF,
        /** Off for the rest of the OpMode. */
        KINETIC_OFF,
        /** Off for the rest of the OpMode. */
        TIMER_OFF
    }

    private static final LoopSection[] SECTIONS = LoopSection.values();

    private final Alerts alerts;
    private final int[] alertId = new int[SECTIONS.length];
    private final long[] faults = new long[SECTIONS.length];
    private final boolean[] logged = new boolean[SECTIONS.length];
    private boolean sticksOnly;
    private LoopSection current;
    private LoopSection lastFault;
    private final LoopSection[] order = new LoopSection[SECTIONS.length * 2];
    private int orderCount;

    public PhaseGuard(Alerts alerts) {
        this.alerts = alerts;
        for (LoopSection s : SECTIONS) {
            alertId[s.ordinal()] = alerts.register("PHASE_" + s.name(), Alerts.Level.ERROR);
        }
    }

    public static SafeAction safeFor(LoopSection s) {
        switch (s) {
            case CLOCK:
                return SafeAction.ZERO_DT;
            case BULK_CLEAR:
            case READ:
            case INTENT:
                return SafeAction.SAFE_ALL;
            case RECORD_INPUTS:
            case RECORD_OUTPUTS:
                return SafeAction.LOGGING_OFF;
            case FUSION:
                return SafeAction.POSE_HOLD;
            case DRIVE:
                return SafeAction.STICKS_ONLY;
            case WRITE:
                return SafeAction.SKIP_WRITES;
            case PUBLISH:
                return SafeAction.PUBLISH_OFF;
            case KINETIC_LOOP:
                return SafeAction.KINETIC_OFF;
            case LOOP_TIMER:
                return SafeAction.TIMER_OFF;
            default:
                return SafeAction.SAFE_MECHANISMS;
        }
    }

    /** The SDK exception that ends an OpMode, matched by name because core imports no SDK type. */
    static final String FORCE_STOP = "ForceStopException";

    public void beginLoop() {
        orderCount = 0;
        current = null;
    }

    /**
     * True when the step finished; false when it threw and the caller must apply {@link #safeFor}. JVM failures and the
     * SDK's force stop are rethrown.
     */
    public boolean run(LoopSection s, Runnable step) {
        current = s;
        if (orderCount < order.length) {
            order[orderCount++] = s;
        }
        try {
            step.run();
            return true;
        } catch (VirtualMachineError | ThreadDeath fatal) {
            throw fatal;
        } catch (Throwable t) {
            if (t instanceof RuntimeException && FORCE_STOP.equals(t.getClass().getSimpleName())) {
                throw (RuntimeException) t;
            }
            fault(s, t);
            return false;
        } finally {
            current = null;
        }
    }

    /** Records a fault of a step (also used when a caller catches one itself). */
    public void fault(LoopSection s, Throwable t) {
        int i = s.ordinal();
        faults[i]++;
        lastFault = s;
        if (!logged[i]) {
            logged[i] = true;
            alerts.raise(alertId[i], t == null ? s.name() : t.toString());
        }
        if (safeFor(s) == SafeAction.STICKS_ONLY) {
            sticksOnly = true;
        }
    }

    public void resetOpMode() {
        sticksOnly = false;
        lastFault = null;
        for (int i = 0; i < faults.length; i++) {
            faults[i] = 0;
            logged[i] = false;
        }
    }

    public boolean sticksOnly() {
        return sticksOnly;
    }

    /** The step running now, or null. */
    public LoopSection current() {
        return current;
    }

    public long faults(LoopSection s) {
        return faults[s.ordinal()];
    }

    public LoopSection lastFault() {
        return lastFault;
    }

    public int alertId(LoopSection s) {
        return alertId[s.ordinal()];
    }

    /** Steps run this loop, in order. */
    public int orderCount() {
        return orderCount;
    }

    public LoopSection orderAt(int i) {
        return order[i];
    }
}
