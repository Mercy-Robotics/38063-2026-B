package org.firstinspires.ftc.teamcode.shot;

import java.io.IOException;
import java.io.InputStream;

/** Where {@code Robot} gets the committed shot surfaces at construction. */
public interface ShotSurfaceSource {
    /** A slot's surface, or null when it failed to load. */
    ShotSurface surface(int slot, ShotSurfaceLoader loader, BallSpec ball, AirSpec air);

    /** No surfaces, and none expected. */
    ShotSurfaceSource NONE = (slot, loader, ball, air) -> null;

    /** Opens one asset by its file name. */
    interface Opener {
        InputStream open(String assetName) throws IOException;
    }

    static ShotSurfaceSource fromStreams(Opener opener) {
        return (slot, loader, ball, air) -> {
            String name = ShotSurfaceFile.assetName(slot);
            try (InputStream in = opener.open(name)) {
                return loader.load(in, ball, air, name);
            } catch (IOException e) {
                return loader.fail(name, e);
            }
        };
    }
}
