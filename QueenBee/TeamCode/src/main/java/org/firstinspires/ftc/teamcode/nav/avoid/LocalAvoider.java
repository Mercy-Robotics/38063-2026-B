package org.firstinspires.ftc.teamcode.nav.avoid;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * Each loop, filters the drive step's field velocity command against the robots and the HIVE frame. Bounded,
 * allocation-free.
 */
public interface LocalAvoider {
    /** {@code nowS}: match time; vx and vy in m/s, field frame. Writes {@code out}. */
    void filter(RobotState state, WorldView world, double nowS, double vxMps, double vyMps, double omegaRadPerS,
                AvoidResult out);

    /** No avoidance: the command passes through unchanged. */
    LocalAvoider PASS = (state, world, nowS, vxMps, vyMps, omegaRadPerS, out) -> {
        out.clear();
        out.vxMps = vxMps;
        out.vyMps = vyMps;
        out.omegaRadPerS = omegaRadPerS;
    };
}
