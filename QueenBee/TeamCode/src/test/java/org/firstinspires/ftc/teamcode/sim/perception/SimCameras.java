package org.firstinspires.ftc.teamcode.sim.perception;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.WorldModel;

/**
 * The webcams of a full match. {@code -Drear=x,y,z,down} (m, m, m, deg) fits the rear one, and
 * {@code -DrearHalf=true} runs it at 320 x 240, a quarter of the work. {@code -Dlens} is the lens the
 * cameras really have and {@code -Dassume} the one the robot's code believes: {@code sdk} (the FTC SDK's C270
 * calibration) or {@code maker} (the maker's 45 x 35 deg). Unset: the robot code's own.
 */
public final class SimCameras {
    private static final boolean HALF = Boolean.getBoolean("rearHalf");
    private static final String REAR = System.getProperty("rear", "");

    private SimCameras() {
    }

    private static CameraModel front(String lens) {
        CameraModel c = CameraModel.fromConfig();
        return lens == null ? c : new CameraModel(f(lens, true) / 2.0, f(lens, false) / 2.0, 160.0, 120.0, c.mountXM(),
                c.mountYM(), c.mountZM(), c.pitchDownRad(), c.yawRad());
    }

    /** Focal length (px at 640 x 480) along the sensor's long or short side. */
    private static double f(String lens, boolean along) {
        return lens == null || lens.equals("sdk") ? 822.3 : along ? 772.6 : 761.2;
    }

    private static CameraModel rear(String lens) {
        if (REAR.isEmpty()) {
            return null;
        }
        String[] m = REAR.split(",");
        int k = HALF ? 2 : 1;
        return new CameraModel(480 / k, 640 / k, f(lens, false) / k, f(lens, true) / k, 240.0 / k, 320.0 / k, Double.parseDouble(m[0]),
                Double.parseDouble(m[1]), Double.parseDouble(m[2]), Math.toRadians(Double.parseDouble(m[3])),
                QbConfig.RearWebcam.YAW_RAD);
    }

    /** The rear camera as it really is, or null. */
    public static CameraModel rear() {
        return rear(System.getProperty("lens"));
    }

    /** The world model with the cameras the robot's code believes it has. */
    public static WorldModel world(TuningView view, PartnerPreset p) {
        String lens = System.getProperty("assume");
        return new WorldModel(view, front(lens), rear(lens), p);
    }

    /** Puts the cameras on the robot. */
    public static void fit(SimWorld world) {
        String lens = System.getProperty("lens");
        GeometricWebcam.on(world, front(lens), null);
        CameraModel rear = rear();
        if (rear != null) {
            GeometricWebcam.Options o = new GeometricWebcam.Options().latencyMs(HALF ? 70 : 120); // a bigger frame takes longer [est]
            o.pixelSigmaPx *= HALF ? 1.0 : 2.0; // the same angle as the front's
            world.rearWebcamModel = new GeometricWebcam(rear, world.arenaSeed + 1, o);
        }
    }
}
