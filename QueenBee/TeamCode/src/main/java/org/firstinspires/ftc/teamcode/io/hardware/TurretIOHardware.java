package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.TurretIO;
import org.firstinspires.ftc.teamcode.io.TurretInputs;
import org.firstinspires.ftc.teamcode.io.TurretOutputs;

/**
 * The turret (ARCHITECTURE.md 6.2, 6.5; M0-NOTES.md N30; decision A4 default): two continuous 25-4 servos (CH servo 0
 * and 1, through the Servo Power Module), both written every loop the power changes (two writes, no Y-signal), and the
 * Through Bore read through {@code frontLeft}'s encoder port from the CH bulk data.
 * <p>
 * <b>The encoder sign (N30).</b> The SDK's {@code setDirection(REVERSE)} on {@code frontLeft} also negates
 * {@code getCurrentPosition()} and {@code getVelocity()}, and the drive direction may change (a config edit, or Pedro
 * setting directions). So the count is first made raw by undoing the motor object's <em>current</em> direction, then the
 * turret's own sign ({@code QbConfig.Directions.TURRET_ENCODER}) is applied: flipping {@code FRONT_LEFT} never flips the
 * turret ({@code TurretIOHardwareTest}). The count is passed as read; the zero offset is {@code TurretZero}'s (M5),
 * never a write to the encoder.
 */
public final class TurretIOHardware implements TurretIO {
    private final CachedCrServo servoA;
    private final CachedCrServo servoB;
    private final CachedMotor encoderMotor;
    private final boolean encoderReversed;
    private final HardwareLoop loop;

    /**
     * @param encoderMotor the motor whose encoder port carries the Through Bore ({@code Ports.TURRET_ENCODER_MOTOR})
     * @param encoderReversed {@code QbConfig.Directions.TURRET_ENCODER} is REVERSE
     */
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
