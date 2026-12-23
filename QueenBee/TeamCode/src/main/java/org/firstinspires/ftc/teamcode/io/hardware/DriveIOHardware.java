package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.DriveIO;
import org.firstinspires.ftc.teamcode.io.DriveInputs;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;

/** The four drive motors (CH motors 0 to 3), power only: the drive encoders are not wired. */
public final class DriveIOHardware implements DriveIO {
    private final CachedMotor[] motors;

    /** Motors in {@link DriveOutputs} order. */
    DriveIOHardware(CachedMotor fl, CachedMotor bl, CachedMotor fr, CachedMotor br) {
        motors = new CachedMotor[] {fl, bl, fr, br};
    }

    @Override
    public void updateInputs(DriveInputs in) {
        boolean all = true;
        long faults = 0;
        for (CachedMotor m : motors) {
            all &= m.connected();
            faults += m.faultCount();
        }
        in.connected = all;
        in.faultCount = (int) Math.min(Integer.MAX_VALUE, faults);
    }

    @Override
    public void applyOutputs(DriveOutputs out) {
        for (int i = 0; i < DriveOutputs.WHEELS; i++) {
            motors[i].setBrake(out.brake);
            motors[i].setPower(out.power(i));
        }
    }
}
