package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.SimWorld;

/**
 * DEFENDER (AUTONOMY.md 11.1 and 12.2): from {@link #shadowFromS} (TELEOP's start by default) it shadows our robot,
 * staying between us and the field center (where our shots go) a hand's width off our side; from {@link #laneFromS} it
 * drives to a lane spot (a face of our HIVE) and sits there. It keeps the PIN rule (G421): when its PIN clock on us
 * reaches {@link #backOffAtPinS} it backs off 1 m for {@link #backOffS}. Holds still before {@link #shadowFromS} (AUTO,
 * G402). Deterministic; no allocation per step.
 */
public final class Defender implements AgentPolicy {
    public double shadowFromS = Arena.TELEOP_START_S;
    public double laneFromS = Double.POSITIVE_INFINITY;
    public double laneX;
    public double laneY;
    public double laneHeading;
    /** Gap kept to our robot while shadowing (m). */
    public double standoffM = 0.05;
    public double maxMps = 1.3;
    public double backOffAtPinS = 2.0;
    public double backOffS = 3.0;
    private double backOffUntilS = Double.NEGATIVE_INFINITY;
    private final double[] scratch = new double[2];
    /** Back-offs taken. */
    public int backOffs;

    /** A defender that shadows from TELEOP's start and never parks in a lane. */
    public Defender() {
    }

    /**
     * A defender that parks from {@code fromS} at the audience face of the HIVE on {@code ourRed}'s half (the 1:20
     * benchmark of AUTONOMY.md 12.2: from match time 38 + 40 = 78 s) [est spot].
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
        if (tS < shadowFromS) {
            Steer.hold(out);
            return;
        }
        if (tS >= laneFromS) {
            Steer.around(self, laneX, laneY, laneHeading, maxMps, out, scratch);
            return;
        }
        Arena a = Arena.of(world);
        SimChassis us = world.chassis;
        if (a.pinOnUsS(self) >= backOffAtPinS) {
            backOffUntilS = tS + backOffS;
            backOffs++;
        }
        double faceUs = StrictMath.atan2(us.yM - self.yM, us.xM - self.xM);
        if (tS < backOffUntilS) {
            double dx = self.xM - us.xM;
            double dy = self.yM - us.yM;
            double d = Math.max(1e-6, Math.hypot(dx, dy));
            Steer.around(self, us.xM + dx / d * 1.0, us.yM + dy / d * 1.0, faceUs, maxMps, out, scratch);
            return;
        }
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double dx = mid - us.xM;
        double dy = mid - us.yM;
        double d = Math.max(1e-6, Math.hypot(dx, dy));
        double off = a.chassisHalfM + self.halfSideM + standoffM;
        double tx = Math.max(self.halfSideM, Math.min(FieldConfig.FIELD_SIZE_M - self.halfSideM, us.xM + dx / d * off));
        double ty = Math.max(self.halfSideM, Math.min(FieldConfig.FIELD_SIZE_M - self.halfSideM, us.yM + dy / d * off));
        Steer.around(self, tx, ty, faceUs, maxMps, out, scratch);
    }
}
