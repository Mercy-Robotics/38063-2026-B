package org.firstinspires.ftc.teamcode.superstructure;

/**
 * The interlock table: each check returns the {@link Refusal} that names the first blocker, or NONE. The shovel's own
 * gates are in {@link ShovelMachine#pullRefusal}.
 */
public final class Interlocks {
    public static final class Facts {
        public boolean zeroValid;
        public boolean liftMoving;
        public ShovelPose shovelPose = ShovelPose.STOW;
        /** DOCK, SEAT, DRAIN, HOLD, or BACK_OFF. */
        public boolean docked;
        /** The shovel lies at INSERT or DRAIN on request, below and ahead of every shot. */
        public boolean shotsWithShovelOut;
        public int limitCount;
        public boolean gateFault;
        public boolean ehLost;
        public boolean disableTurret;
        public boolean disableLift;
        public boolean disableShooter;
        public boolean turretRangeLatched;
        public boolean liftRangeLatched;
    }

    private Refusal last = Refusal.NONE;

    /** Any aim power or shot needs a valid zero, no range latch, and no pit switch. */
    public Refusal turretAim(Facts f) {
        if (f.disableTurret) {
            return Refusal.PIT_DISABLED;
        }
        if (f.turretRangeLatched) {
            return Refusal.RANGE_LATCH;
        }
        if (!f.zeroValid) {
            return Refusal.ZERO_INVALID;
        }
        return Refusal.NONE;
    }

    /** One gate turn. */
    public Refusal feed(Facts f) {
        Refusal r = turretAim(f);
        if (r != Refusal.NONE) {
            return r;
        }
        if (f.disableShooter) {
            return Refusal.PIT_DISABLED;
        }
        if ((f.shovelPose.isOut() || f.docked) && !f.shotsWithShovelOut) {
            return Refusal.SHOT_SHOVEL_OUT;
        }
        if (f.liftMoving) {
            return Refusal.LIFT_MOVING;
        }
        if (f.gateFault) {
            return Refusal.GATE_FAULT;
        }
        if (f.ehLost) {
            return Refusal.EH_LOST;
        }
        return Refusal.NONE;
    }

    public Refusal collect(Facts f, int cap) {
        if (f.limitCount >= cap) {
            return Refusal.COUNT_FULL;
        }
        if (f.shovelPose != ShovelPose.STOW || f.docked) {
            return Refusal.SHOVEL_MOUTH_CLOSED;
        }
        return Refusal.NONE;
    }

    public Refusal liftMove(Facts f) {
        if (f.disableLift) {
            return Refusal.PIT_DISABLED;
        }
        if (f.liftRangeLatched) {
            return Refusal.RANGE_LATCH;
        }
        if (!f.shovelPose.liftMayMove() || f.docked) {
            return Refusal.LIFT_SHOVEL_OUT;
        }
        return Refusal.NONE;
    }

    /** True on the first loop of a refusal episode, so the rumble comes once. */
    public boolean episode(Refusal r) {
        Refusal now = r == null ? Refusal.NONE : r;
        boolean first = now != Refusal.NONE && now != last;
        last = now;
        return first;
    }
}
