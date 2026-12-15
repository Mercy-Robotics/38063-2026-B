package org.firstinspires.ftc.shared.bench;

/** The FL-03 kernel list, in report order: K1 to K6, K7 (pathfinder call), and K7grid (its grid build). */
public final class Kernels {
    private Kernels() {
    }

    /** The ids, in {@link #all()} order. */
    public static final String[] IDS = {"K1", "K2", "K3", "K4", "K5", "K6", "K7", "K7grid"};

    /** New instances (not set up) of every kernel. */
    public static Kernel[] all() {
        return new Kernel[]{new K1Rk4Flight(), new K2Filter3(), new K3SurfaceLookup(), new K4MedianSlew(),
                new K5PlannerSearch(), new K6SurfaceBuild(), PathfinderKernel.find(), PathfinderKernel.gridBuild()};
    }

    /** A new instance of one kernel; throws IllegalArgumentException for an unknown id. */
    public static Kernel byId(String id) {
        for (Kernel k : all()) {
            if (k.id().equals(id)) {
                return k;
            }
        }
        throw new IllegalArgumentException("unknown kernel " + id);
    }

    /** True for the kernels held to 0 bytes per call after setup (all but the pathfinder parts). */
    public static boolean allocationFree(String id) {
        return !id.startsWith("K7");
    }
}
