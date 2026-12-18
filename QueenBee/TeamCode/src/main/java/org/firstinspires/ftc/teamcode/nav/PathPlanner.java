package org.firstinspires.ftc.teamcode.nav;

/**
 * The path planner (AUTONOMY.md 7; lane C implements it as {@code nav/PathService} over Kinetic's pathfinder). Two
 * faces: {@link #request} and {@link #poll} on the loop thread (non-blocking, no allocation; the work runs on the
 * compute worker's PATH priority, or inline in the sim and replay), and {@link #planNow} for INIT and tests. Contract
 * file: only the integrator changes it.
 */
public interface PathPlanner {
    /** Posts a plan for a copy of {@code req}. */
    void request(PathRequest req);

    /** Copies the newest finished path into {@code out}; false if none is newer than the last poll. */
    boolean poll(PathResult out);

    /** Plans on the caller's thread (INIT and tests only; may allocate inside the pathfinder's allowance). */
    boolean planNow(PathRequest req, PathResult out);

    /**
     * A straight segment from start to goal, no obstacle check: the stand-in until lane C's service lands. One instance
     * per user (it keeps the last result), so no state is shared between OpModes.
     */
    final class Straight implements PathPlanner {
        private final PathResult last = new PathResult();
        private long lastSeq;
        private long polledSeq;

        @Override
        public void request(PathRequest req) {
            planNow(req, last);
            lastSeq = req.seq;
        }

        @Override
        public boolean poll(PathResult out) {
            if (lastSeq == 0 || lastSeq == polledSeq) {
                return false;
            }
            polledSeq = lastSeq;
            out.copyFrom(last);
            return true;
        }

        @Override
        public boolean planNow(PathRequest req, PathResult out) {
            out.clear();
            double dx = req.goalXM - req.startXM;
            double dy = req.goalYM - req.startYM;
            out.valid = true;
            out.seq = req.seq;
            out.reason = PathResult.OK;
            out.segmentCount = 1;
            for (int i = 0; i < 4; i++) {
                out.pointX[i] = req.startXM + dx * i / 3.0;
                out.pointY[i] = req.startYM + dy * i / 3.0;
            }
            out.endHeadingRad = req.goalHeadingRad;
            out.lengthM = StrictMath.hypot(dx, dy);
            out.durationS = out.lengthM / 1.4;
            return true;
        }
    }
}
