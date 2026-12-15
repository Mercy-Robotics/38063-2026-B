package org.firstinspires.ftc.teamcode.shot;

import java.io.IOException;
import java.io.InputStream;

/**
 * Where {@code Robot} gets the committed shot surfaces at construction (SHOT-PHYSICS.md 8.3; M4-PLAN.md 7 step 1): one
 * call per slot, setup only, never in the loop. The robot opens {@code assets/queenbee/} plus
 * {@link ShotSurfaceFile#assetName} through the OpMode's asset manager ({@link #fromStreams}); the sim and the tests
 * may hand back surfaces they already hold. A source that cannot give a surface returns null after the loader raised its
 * {@code SHOT_SURFACE_LOAD_FAILED} alert (G20: MANUAL preset only).
 */
public interface ShotSurfaceSource {
    /**
     * The committed surface of a slot ({@link ShotSurfaceRebuild#SLOT_POLLEN}, {@code SLOT_NECTAR}, {@code SLOT_LOB}),
     * or null.
     *
     * @param loader the robot's loader (its alert is the one a failed load raises)
     * @param ball   the slot's ball from the committed tunables
     * @param air    the event air from the committed tunables
     */
    ShotSurface surface(int slot, ShotSurfaceLoader loader, BallSpec ball, AirSpec air);

    /** No source given (bare test robots): no surface, no load attempted, the INIT line says "not loaded". */
    ShotSurfaceSource NONE = (slot, loader, ball, air) -> null;

    /** Opens one asset by its file name (for example {@code shot-pollen.bin}); the caller closes the stream. */
    interface Opener {
        InputStream open(String assetName) throws IOException;
    }

    /** A source that reads each slot's asset through {@code opener} and the robot's loader. */
    static ShotSurfaceSource fromStreams(Opener opener) {
        return (slot, loader, ball, air) -> {
            String name = ShotSurfaceFile.assetName(slot);
            try (InputStream in = opener.open(name)) {
                return loader.load(in, ball, air, name);
            } catch (IOException e) {
                // the asset did not open: the loader reports the same error through its alert
                final IOException failure = e;
                InputStream failing = new InputStream() {
                    @Override
                    public int read() throws IOException {
                        throw failure;
                    }
                };
                return loader.load(failing, ball, air, name);
            }
        };
    }
}
