package org.firstinspires.ftc.teamcode.io.hardware;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

/**
 * The robot's {@link DeviceSource}: {@code HardwareMap.tryGet} for every device (null when the name is missing or of
 * another type), each lookup in its own catch so INIT never throws (ARCHITECTURE.md 7.1). The Control Hub is the
 * {@link LynxModule} that is the parent (USB or embedded), the Expansion Hub the one that is not [VERIFY FL-01 on the
 * robot].
 */
final class HardwareMapSource implements DeviceSource {
    private final HardwareMap map;
    private final Gamepad g1;
    private final Gamepad g2;

    HardwareMapSource(HardwareMap map, Gamepad g1, Gamepad g2) {
        this.map = map;
        this.g1 = g1;
        this.g2 = g2;
    }

    @Override
    public Dev.Hub hub(boolean ch) {
        try {
            for (LynxModule m : map.getAll(LynxModule.class)) {
                if (m.isParent() == ch) {
                    return new SdkDev.HubImpl(m);
                }
            }
        } catch (Throwable t) {
            // missing
        }
        return null;
    }

    @Override
    public Dev.Motor motor(String name) {
        try {
            DcMotorEx m = map.tryGet(DcMotorEx.class, name);
            return m == null ? null : new SdkDev.MotorImpl(m);
        } catch (Throwable t) {
            return null;
        }
    }

    @Override
    public Dev.Servo servo(String name) {
        try {
            Servo s = map.tryGet(Servo.class, name);
            return s == null ? null : new SdkDev.ServoImpl(s);
        } catch (Throwable t) {
            return null;
        }
    }

    @Override
    public Dev.CrServo crServo(String name) {
        try {
            CRServo s = map.tryGet(CRServo.class, name);
            return s == null ? null : new SdkDev.CrServoImpl(s);
        } catch (Throwable t) {
            return null;
        }
    }

    @Override
    public Dev.Analog analog(String name) {
        try {
            AnalogInput a = map.tryGet(AnalogInput.class, name);
            return a == null ? null : new SdkDev.AnalogImpl(a);
        } catch (Throwable t) {
            return null;
        }
    }

    @Override
    public Dev.Digital digital(String name) {
        try {
            DigitalChannel d = map.tryGet(DigitalChannel.class, name);
            return d == null ? null : new SdkDev.DigitalImpl(d);
        } catch (Throwable t) {
            return null;
        }
    }

    @Override
    public Dev.Pinpoint pinpoint(String name) {
        return OdometryIOHardware.sdk(map, name);
    }

    @Override
    public Dev.Imu imu(String name) {
        try {
            IMU i = map.tryGet(IMU.class, name);
            return i == null ? null : new SdkDev.ImuImpl(i);
        } catch (Throwable t) {
            return null;
        }
    }

    @Override
    public Dev.Limelight limelight(String name) {
        try {
            Limelight3A l = map.tryGet(Limelight3A.class, name);
            if (l == null) {
                return null;
            }
            l.start();
            return new SdkDev.LimelightImpl(l);
        } catch (Throwable t) {
            return null;
        }
    }

    @Override
    public Dev.Range range(String name) {
        try {
            Rev2mDistanceSensor r = map.tryGet(Rev2mDistanceSensor.class, name);
            return r == null ? null : new SdkDev.RangeImpl(r);
        } catch (Throwable t) {
            return null;
        }
    }

    @Override
    public Dev.Color color(String name) {
        try {
            ColorSensor c = map.tryGet(ColorSensor.class, name);
            return c == null ? null : new SdkDev.ColorImpl(c);
        } catch (Throwable t) {
            return null;
        }
    }

    @Override
    public boolean webcam(String name) {
        try {
            return map.tryGet(WebcamName.class, name) != null;
        } catch (Throwable t) {
            return false;
        }
    }

    @Override
    public WebcamName webcamName(String name) {
        try {
            return map.tryGet(WebcamName.class, name);
        } catch (Throwable t) {
            return null;
        }
    }

    @Override
    public Dev.Pad pad(int index) {
        Gamepad g = index == 0 ? g1 : g2;
        return g == null ? null : new SdkDev.PadImpl(g);
    }
}
