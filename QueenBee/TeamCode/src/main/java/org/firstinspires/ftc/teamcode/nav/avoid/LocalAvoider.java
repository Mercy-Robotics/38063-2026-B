package org.firstinspires.ftc.teamcode.nav.avoid;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The last half second (AUTONOMY.md 8): each loop, after the drive step computes its field velocity command, the
 * filter slows, stops, slides along the HIVE frame, yields, or backs off. Pure, bounded (3 tracks plus the static
 * keep-outs), zero allocation. Lane C implements it. Contract file: only the integrator changes it.
 */
public interface LocalAvoider {
    /**
     * Filters the command (vx, vy m/s field frame, omega rad/s) for the robot in {@code state} among {@code world}'s
     * tracks at match time {@code nowS}; writes {@code out}.
     */
    void filter(RobotState state, WorldView world, double nowS, double vxMps, double vyMps, double omegaRadPerS,
                AvoidResult out);

    /** No avoidance: the command passes through unchanged. */
    LocalAvoider PASS = new LocalAvoider() {
        @Override
        public void filter(RobotState state, WorldView world, double nowS, double vxMps, double vyMps,
                           double omegaRadPerS, AvoidResult out) {
            out.clear();
            out.vxMps = vxMps;
            out.vyMps = vyMps;
            out.omegaRadPerS = omegaRadPerS;
        }
    };
}
