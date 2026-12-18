package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.logging.AScopeView;
import org.firstinspires.ftc.teamcode.nav.PathResult;

/**
 * A {@code nav.PathResult} read as the view's {@link AScopeView.PathSource} (the pure logging package cannot import
 * {@code nav}); the robot wiring needs the same few lines. Reads the result's fields live, no allocation.
 */
public final class PathResultSource implements AScopeView.PathSource {
    private final PathResult path;

    public PathResultSource(PathResult path) {
        this.path = path;
    }

    @Override
    public boolean pathValid() {
        return path.valid;
    }

    @Override
    public long pathSeq() {
        return path.seq;
    }

    @Override
    public int pathSegments() {
        return path.segmentCount;
    }

    @Override
    public double pathX(int i) {
        return path.pointX[i];
    }

    @Override
    public double pathY(int i) {
        return path.pointY[i];
    }
}
