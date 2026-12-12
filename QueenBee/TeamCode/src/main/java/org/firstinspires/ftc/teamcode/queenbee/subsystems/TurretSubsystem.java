package org.firstinspires.ftc.teamcode.queenbee.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.queenbee.config.HardwareNames;
import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants;
import org.firstinspires.ftc.teamcode.queenbee.hardware.Devices;

/**
 * Turret hardware: the two goBILDA 25-4 continuous servos ({@code turretA}, {@code turretB}) and the REV Through Bore, read
 * through the front-left drive motor's encoder port ({@link HardwareNames#TURRET_ENCODER}). No switch: the turret homes against
 * its hard stop ({@code logic.turret.TurretHoming}). Logic: {@code logic.turret}.
 */
public final class TurretSubsystem {
    private final CRServo a;
    private final CRServo b;
    private final DcMotorEx encoderHost;

    public TurretSubsystem(Devices d, DcMotorEx frontLeft) {
        a = d.get(CRServo.class, HardwareNames.TURRET_A);
        b = d.get(CRServo.class, HardwareNames.TURRET_B);
        encoderHost = frontLeft;
    }

    /** Raw turret angle (deg) from the Through Bore, before the zero offset. */
    public double rawDeg() {
        if (encoderHost == null) {
            return 0.0;
        }
        return QueenBeeConstants.Turret.ENCODER_SIGN * encoderHost.getCurrentPosition() * 360.0
                / QueenBeeConstants.Turret.COUNTS_PER_REV;
    }

    /** Both servos get the same power (both drive the ring through 64T pinions). */
    public void setPower(double p) {
        if (a != null) {
            a.setPower(p);
        }
        if (b != null) {
            b.setPower(p);
        }
    }

    public boolean present() {
        return (a != null || b != null) && encoderHost != null;
    }
}
