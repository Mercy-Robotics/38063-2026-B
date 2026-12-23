package org.firstinspires.ftc.teamcode.io.hardware;

import java.util.function.Function;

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

/** The devices of the robot's {@code HardwareMap}. */
final class HardwareMapSource implements DeviceSource {
    private final HardwareMap map;
    private final Gamepad g1;
    private final Gamepad g2;

    HardwareMapSource(HardwareMap map, Gamepad g1, Gamepad g2) {
        this.map = map;
        this.g1 = g1;
        this.g2 = g2;
    }

    /** The device wrapped by {@code adapter}, or null when it is missing, of another type, or the lookup throws. */
    private <S, D> D get(Class<S> type, String name, Function<S, D> adapter) {
        try {
            S device = map.tryGet(type, name);
            return device == null ? null : adapter.apply(device);
        } catch (Throwable t) {
            return null;
        }
    }

    /** The Control Hub is the parent module (USB or embedded) [VERIFY FL-01]. */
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
        return get(DcMotorEx.class, name, SdkDev.MotorImpl::new);
    }

    @Override
    public Dev.Servo servo(String name) {
        return get(Servo.class, name, SdkDev.ServoImpl::new);
    }

    @Override
    public Dev.CrServo crServo(String name) {
        return get(CRServo.class, name, SdkDev.CrServoImpl::new);
    }

    @Override
    public Dev.Analog analog(String name) {
        return get(AnalogInput.class, name, SdkDev.AnalogImpl::new);
    }

    @Override
    public Dev.Digital digital(String name) {
        return get(DigitalChannel.class, name, SdkDev.DigitalImpl::new);
    }

    @Override
    public Dev.Pinpoint pinpoint(String name) {
        return OdometryIOHardware.sdk(map, name);
    }

    @Override
    public Dev.Imu imu(String name) {
        return get(IMU.class, name, SdkDev.ImuImpl::new);
    }

    @Override
    public Dev.Limelight limelight(String name) {
        return get(Limelight3A.class, name, l -> {
            l.start();
            return new SdkDev.LimelightImpl(l);
        });
    }

    @Override
    public Dev.Range range(String name) {
        return get(Rev2mDistanceSensor.class, name, SdkDev.RangeImpl::new);
    }

    @Override
    public Dev.Color color(String name) {
        return get(ColorSensor.class, name, SdkDev.ColorImpl::new);
    }

    @Override
    public boolean webcam(String name) {
        return webcamName(name) != null;
    }

    @Override
    public WebcamName webcamName(String name) {
        return get(WebcamName.class, name, w -> w);
    }

    @Override
    public Dev.Pad pad(int index) {
        Gamepad g = index == 0 ? g1 : g2;
        return g == null ? null : new SdkDev.PadImpl(g, index + 1);
    }
}
