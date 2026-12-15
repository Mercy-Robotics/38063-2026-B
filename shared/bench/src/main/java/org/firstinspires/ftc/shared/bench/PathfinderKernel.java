package org.firstinspires.ftc.shared.bench;

import com.kinetic.auto.KineticKeepOut;
import com.kinetic.auto.KineticPath;
import com.kinetic.auto.KineticPathfinder;
import com.kinetic.auto.KineticProject;

import java.util.ArrayList;
import java.util.List;

/**
 * K7: {@code com.kinetic.auto.KineticPathfinder} on a field-size grid (TEST-PLAN.md 8.4 FL-03). No field dimensions: the
 * grid is a round 3.6 m square, the keep-outs are synthetic rectangles, and one circle stands for a partner robot; the
 * robot is Kinetic's default footprint. Two parts, timed and reported separately: {@link #find()} ({@code K7}, one
 * whole {@code KineticPathfinder.find}, which builds its own grid) and {@link #gridBuild()} ({@code K7grid}, the grid
 * build alone). The pathfinder allocates, so its bytes per call are reported, not held to 0. The checksum uses whole-inch
 * waypoint anchors, so a last-bit difference in Kinetic's math between the laptop and the hub cannot change it.
 * The one {@code shared/} class allowed to import {@code com.kinetic.auto}.
 */
public final class PathfinderKernel implements Kernel {
    /** The synthetic square (m), turned into inches for Kinetic. */
    static final double GRID_M = 3.6;
    static final double M_PER_IN = 0.0254;
    static final String ALLIANCE = "red";

    private final boolean gridOnly;
    private KineticProject project;

    private PathfinderKernel(boolean gridOnly) {
        this.gridOnly = gridOnly;
    }

    /** {@code K7}: one whole pathfinder call. */
    public static PathfinderKernel find() {
        return new PathfinderKernel(false);
    }

    /** {@code K7grid}: the inflated occupancy grid build alone. */
    public static PathfinderKernel gridBuild() {
        return new PathfinderKernel(true);
    }

    @Override
    public String id() {
        return gridOnly ? "K7grid" : "K7";
    }

    @Override
    public void setup() {
        project = syntheticProject();
    }

    /** The synthetic project: Kinetic's defaults on a 3.6 m square with two walls and a partner circle. */
    static KineticProject syntheticProject() {
        KineticProject d = KineticProject.defaults();
        double size = GRID_M / M_PER_IN;
        List<KineticKeepOut> keepOut = new ArrayList<KineticKeepOut>();
        keepOut.add(KineticKeepOut.rect("w1", "synthetic wall 1", 45, 70, 10, 40, 0, 0));
        keepOut.add(KineticKeepOut.rect("w2", "synthetic wall 2", 95, 70, 10, 40, 0, 0));
        keepOut.add(KineticKeepOut.circle("p1", "synthetic partner", 70, 70, 6, 0));
        return new KineticProject(d.frame, "synthetic", size, d.fieldTiles, d.robot, d.holonomic, d.defaultConstraints,
                d.batteryScale, d.allianceFlip, d.defaultAlliance, d.controller, null, keepOut, 0, d.collisionMode,
                null);
    }

    @Override
    public long call(int i) {
        if (gridOnly) {
            KineticPathfinder.Grid g = KineticPathfinder.buildGrid(project, ALLIANCE, false);
            long blocked = 0;
            for (boolean b : g.blocked) {
                if (b) {
                    blocked++;
                }
            }
            return blocked * 1000 + g.cols;
        }
        double sx = 22 + (i % 3) * 4;
        double sy = 20;
        double gx = 118;
        double gy = 116 + (i % 2) * 4;
        KineticPathfinder.Result r = KineticPathfinder.find(sx, sy, 0, gx, gy, 90, project, ALLIANCE, false);
        if (!r.ok()) {
            return -1;
        }
        long sum = r.path.waypoints.size();
        for (KineticPath.Waypoint w : r.path.waypoints) {
            sum = sum * 31 + Math.round(w.ax) * 1000 + Math.round(w.ay);
        }
        return sum;
    }

    @Override
    public int callsPerRun() {
        return gridOnly ? 650 : 300;
    }

    @Override
    public int warmupCalls() {
        return gridOnly ? 300 : 150;
    }

    @Override
    public long expectedChecksum() {
        return gridOnly ? Checksums.K7_GRID : Checksums.K7;
    }
}
