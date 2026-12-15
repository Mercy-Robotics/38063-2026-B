package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.shot.AirSpec;
import org.firstinspires.ftc.teamcode.shot.BallSpec;
import org.firstinspires.ftc.teamcode.shot.ShotSurface;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceFile;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceLoader;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceSource;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceWriter;

import java.io.ByteArrayInputStream;
import java.io.IOException;
import java.nio.file.Files;

/**
 * The committed shot surfaces for the sim and replay robots (M4-PLAN.md 1.2: "the surface from the committed asset"):
 * each {@code assets/queenbee/shot-*.bin} is read and loaded through the first robot's {@link ShotSurfaceLoader} once per
 * test JVM, then the same surface object is handed to every later robot (a surface is read-only, so sharing it is
 * safe and saves about 0.1 s per robot). A missing or bad asset fails through the loader as it would on the robot.
 */
public final class SimShotSurfaces {
    private static final ShotSurface[] CACHE = new ShotSurface[ShotSurfaceRebuild.SLOTS];

    private SimShotSurfaces() {
    }

    /** The committed assets, loaded once per JVM. */
    public static final ShotSurfaceSource COMMITTED = SimShotSurfaces::surface;

    private static synchronized ShotSurface surface(int slot, ShotSurfaceLoader loader, BallSpec ball, AirSpec air) {
        ShotSurface s = CACHE[slot];
        if (s != null) {
            return s;
        }
        String name = ShotSurfaceFile.assetName(slot);
        byte[] bytes;
        try {
            bytes = Files.readAllBytes(ShotSurfaceWriter.assetFile(slot).toPath());
        } catch (IOException e) {
            bytes = new byte[0];
        }
        s = loader.load(new ByteArrayInputStream(bytes), ball, air, name);
        CACHE[slot] = s;
        return s;
    }
}
