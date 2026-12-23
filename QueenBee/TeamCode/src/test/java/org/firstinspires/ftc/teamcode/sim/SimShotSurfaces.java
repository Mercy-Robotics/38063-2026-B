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

/** Loads each committed shot surface once per test JVM and shares it (read-only). */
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
