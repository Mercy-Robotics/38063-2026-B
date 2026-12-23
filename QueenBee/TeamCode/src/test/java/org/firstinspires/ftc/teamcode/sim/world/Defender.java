package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.SimWorld;

/**
 * In TELEOP it shadows our robot, staying between us and the field center; from {@link #laneFromS} it drives to a spot at a
 * face of our HIVE and sits there. It keeps the PIN rule (G421): when its PIN clock on us reaches
 * {@link #BACK_OFF_AT_PIN_S} it backs off 1 m for {@link #BACK_OFF_S}. It holds still in AUTO (G402).
 */
public final class Defender implements AgentPolicy {
    public double laneFromS = Double.POSITIVE_INFINITY;
    public double laneX;
    public double laneY;
    public double laneHeading;
    /** Gap kept to our robot while shadowing (m). */
    private static final double STANDOFF_M = 0.05;
    private static final double MAX_MPS = 1.3;
    private static final double BACK_OFF_AT_PIN_S = 2.0;
    private static final double BACK_OFF_S = 3.0;
    private double backOffUntilS = Double.NEGATIVE_INFINITY;
    private final double[] scratch = new double[2];

    /** A defender that shadows from TELEOP's start and never parks in a lane. */
    public Defender() {
    }

    /**
     * A defender that parks from {@code fromS} at the audience face of the HIVE on {@code ourRed}'s half.
     */
    public static Defender audienceFace(boolean ourRed, double fromS) {
        Defender d = new Defender();
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double y = mid - FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 - SimAgent.MAX_HALF_SIDE_M - 0.06;
        double x = mid - FieldConfig.HIVE_FRAME_WIDTH_M / 4.0;
        if (!ourRed) {
            x = FieldConfig.FIELD_SIZE_M - x;
            y = FieldConfig.FIELD_SIZE_M - y;
        }
        d.laneFromS = fromS;
        d.laneX = x;
        d.laneY = y;
        d.laneHeading = ourRed ? 0.5 * StrictMath.PI : -0.5 * StrictMath.PI;
        return d;
    }

    @Override
    public void command(SimAgent self, SimWorld world, double tS, double[] out) {
        if (tS < Arena.TELEOP_START_S) {
            Steer.hold(out);
            return;
        }
        if (tS >= laneFromS) {
            Steer.around(self, laneX, laneY, laneHeading, MAX_MPS, out, scratch);
            return;
        }
        Arena a = Arena.of(world);
        SimChassis us = world.chassis;
        if (a.pinOnUsS(self) >= BACK_OFF_AT_PIN_S) {
            backOffUntilS = tS + BACK_OFF_S;
        }
        double faceUs = StrictMath.atan2(us.yM - self.yM, us.xM - self.xM);
        if (tS < backOffUntilS) {
            double dx = self.xM - us.xM;
            double dy = self.yM - us.yM;
            double d = Math.max(1e-6, Math.hypot(dx, dy));
            Steer.around(self, us.xM + dx / d * 1.0, us.yM + dy / d * 1.0, faceUs, MAX_MPS, out, scratch);
            return;
        }
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double dx = mid - us.xM;
        double dy = mid - us.yM;
        double d = Math.max(1e-6, Math.hypot(dx, dy));
        double off = a.chassisHalfM + self.halfSideM + STANDOFF_M;
        double tx = Math.max(self.halfSideM, Math.min(FieldConfig.FIELD_SIZE_M - self.halfSideM, us.xM + dx / d * off));
        double ty = Math.max(self.halfSideM, Math.min(FieldConfig.FIELD_SIZE_M - self.halfSideM, us.yM + dy / d * off));
        Steer.around(self, tx, ty, faceUs, MAX_MPS, out, scratch);
    }
}
