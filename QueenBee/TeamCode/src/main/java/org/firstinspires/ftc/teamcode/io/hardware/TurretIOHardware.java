package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.TurretIO;
import org.firstinspires.ftc.teamcode.io.TurretInputs;
import org.firstinspires.ftc.teamcode.io.TurretOutputs;

/**
 * The turret's two servos (CH servo 0 and 1) and the Through Bore, read through {@code frontLeft}'s encoder port. The SDK's
 * REVERSE on {@code frontLeft} also negates its count, so the motor object's current direction is undone before the turret's
 * own sign is applied: flipping {@code FRONT_LEFT} never flips the turret. The zero offset is {@code TurretZero}'s, never a
 * write to the encoder.
 */
public final class TurretIOHardware implements TurretIO {
    private final CachedCrServo servoA;
    private final CachedCrServo servoB;
    private final CachedMotor encoderMotor;
    private final boolean encoderReversed;
    private final HardwareLoop loop;

    TurretIOHardware(CachedCrServo servoA, CachedCrServo servoB, CachedMotor encoderMotor, boolean encoderReversed,
            HardwareLoop loop) {
        this.servoA = servoA;
        this.servoB = servoB;
        this.encoderMotor = encoderMotor;
        this.encoderReversed = encoderReversed;
        this.loop = loop;
    }

    @Override
    public void updateInputs(TurretInputs in) {
        Dev.Motor m = encoderMotor.dev();
        if (m == null || !loop.chOk) {
            in.connected = false;
            return;
        }
        try {
            int pos = m.position();
            double vel = m.velocity();
            int sign = (m.reversed() ? -1 : 1) * (encoderReversed ? -1 : 1);
            in.rawCounts = (long) sign * pos;
            in.rawCountsPerS = sign * vel;
            in.connected = servoA.present() && servoB.present();
        } catch (Throwable t) {
            in.connected = false;
            encoderMotor.fault();
        }
        in.sampleNs = loop.chSampleNs;
    }

    @Override
    public void applyOutputs(TurretOutputs out) {
        servoA.setPower(out.power);
        servoB.setPower(out.power);
    }
}
