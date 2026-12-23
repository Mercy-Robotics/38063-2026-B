package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.logging.AScopeView;
import org.firstinspires.ftc.teamcode.nav.PathResult;

/**
 * A {@code nav.PathResult} as the view's path source (the logging package cannot import {@code nav}); no
 * allocation.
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
