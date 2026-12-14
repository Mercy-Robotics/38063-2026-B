package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.io.DriveIO;
import org.firstinspires.ftc.teamcode.io.DriveInputs;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;

/**
 * The four drive motors (CH motors 0 to 3, power only; ARCHITECTURE.md 6.2). The drive encoders are not wired (the
 * frontLeft encoder port carries the turret Through Bore), so the inputs are only the connected flag and the fault count.
 * Powers go through the write cache in {@link DriveOutputs} order (FL, BL, FR, BR); {@code DriveOutputs} has already
 * turned a NaN into 0. A brake change is one slow write per motor. Never throws.
 */
public final class DriveIOHardware implements DriveIO {
    private final CachedMotor[] motors;

    /** Motors in {@link DriveOutputs} order (FL, BL, FR, BR); a missing one is null inside its {@link CachedMotor}. */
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
