package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * Contact anchors (LOCALIZATION.md 10; decision 15; the skeleton class adapted in place, SI): a flat face stalled
 * against a wall at a known station fixes the axes the contact sets, through {@link RangeLayer}.
 * <ul>
 *   <li><b>START</b>: one face on the start wall. A seed, not an update: {@link #startSigmas} gives the 7.6 covariance in
 *       wall axes, and {@code QbLocalizer.seed} applies it.</li>
 *   <li><b>GARDEN_CORNER</b> (RED; BLUE is the half turn): front on the red wall, left side on the audience wall,
 *       heading pi. Fixes x and y (two rows); fixes heading (1 deg) only when the heading is already within
 *       {@link Params#headingFixMaxRad} and the turn rate stayed under {@link Params#stillTurnRadPerS} for the whole
 *       stall.</li>
 *   <li><b>LOADING_ZONE</b>: front on the alliance wall inside the zone. Fixes the wall normal only, never heading.</li>
 *   <li><b>FLOWER_DOCK</b>: refused as {@code ANCHORS_DISABLED} while {@code FLOWER_DOCK_ENABLED} is false (M3-PLAN G8:
 *       SHOVEL-SPEC-v2 is provisional and the dock stop has no manual value). No shovel or FLOWER contact number is used
 *       here.</li>
 * </ul>
 * The robot center's distance from a contact plane uses the actual heading: {@code c = h_n cos t + h_a |sin t|} (a
 * turned robot touches with a corner). The contact plane is the wall face moved in by the rail inset
 * ({@code FieldConfig.FIELD_RAIL_INSET_M}). Detection (10.2): all held for the stall time, chassis speed under the
 * stall speed, the drive command pushing into every contact face, the pose within the window on each fixed axis and the
 * heading within the heading window. One anchor per contact; it re-arms when the robot leaves. No allocation. Pure Java.
 */
@PortedFrom("skeleton:logic/field/ContactAnchors.java")
public final class ContactAnchors {
    /** The contact stations (10.1). */
    public enum Station { START, GARDEN_CORNER, LOADING_ZONE, FLOWER_DOCK }

    private static final Station[] STATIONS = Station.values();

    /** The anchor tunables (SI), filled from {@code QbTuning.Loc} through the tuning view. */
    public static final class Params {
        public boolean enabled = true;
        /** M3-PLAN G8: false until SHOVEL-SPEC-v2 is approved and the dock stop is measured. */
        public boolean flowerDockEnabled; // VERIFY
        public double windowM = 0.1016;
        public double headingWindowRad = StrictMath.toRadians(10.0);
        public double headingFixMaxRad = StrictMath.toRadians(2.0);
        public double stillTurnRadPerS = StrictMath.toRadians(2.0);
        public double stallSpeedMps = 0.05;
        public double pushMin = 0.08;
        public double stallS = 0.3;
        public double loadingMarginM = 0.0508;
        public double sigmaM = 0.003;
        public double sigmaHeadingRad = StrictMath.toRadians(1.0);
        /**
         * The consistency limit for anchors (10.3: "only the consistency gate with a wide limit", their job is to fix big
         * errors) [est, TUNE].
         */
        public double chiLimit = 100.0;
    }

    /** The robot half-extents (m): normal to the front contact and along it, and the left side. */
    private static final double FRONT_M = QbConfig.Size.EXTENT_FRONT_M;
    private static final double HALF_WIDTH_M = QbConfig.Size.EXTENT_LEFT_M;
    private static final double HALF_LENGTH_M = 0.5 * (QbConfig.Size.EXTENT_FRONT_M + QbConfig.Size.EXTENT_REAR_M);

    private final Params params;
    private final RangeLayer.Gate gate = new RangeLayer.Gate();
    private final double[] r4 = new double[4];
    private final long[] sinceNs = new long[STATIONS.length];
    private final boolean[] timing = new boolean[STATIONS.length];
    private final boolean[] fired = new boolean[STATIONS.length];
    private final boolean[] turnStill = new boolean[STATIONS.length];
    private final double size = FieldConfig.FIELD_SIZE_M;
    private final double inset = FieldConfig.FIELD_RAIL_INSET_M;
    private boolean pushTiming;
    private long pushSinceNs;
    private RejectReason lastReason = RejectReason.NONE;
    private Station lastStation;
    private int updates;

    public ContactAnchors(Params params) {
        this.params = params;
    }

    /** Forgets every stall and fired mark (a new OpMode). */
    public void clear() {
        for (int i = 0; i < STATIONS.length; i++) {
            timing[i] = false;
            fired[i] = false;
            turnStill[i] = false;
        }
        pushTiming = false;
        lastReason = RejectReason.NONE;
        lastStation = null;
    }

    /** The reason of the last attempt (NONE when it fired or nothing was tried this loop). */
    public RejectReason lastReason() {
        return lastReason;
    }

    /** The station of the last attempt (null if none). */
    public Station lastStation() {
        return lastStation;
    }

    /** Anchor updates applied since construction. */
    public int updates() {
        return updates;
    }

    /**
     * The START seed covariance (7.6): normal sigma (m; touching the rail), along sigma (m; hand placement), heading
     * sigma (rad). Filled into {@code out3}.
     */
    public static void startSigmas(double[] out3) {
        out3[0] = 0.003;
        out3[1] = 0.025;
        out3[2] = StrictMath.toRadians(1.5);
    }

    /** The center's distance from a contact plane for half-extents normal and along, turned {@code offSquareRad}. */
    public static double centerFromPlaneM(double normalHalfM, double alongHalfM, double offSquareRad) {
        double t = Math.abs(offSquareRad);
        return normalHalfM * StrictMath.cos(t) + alongHalfM * StrictMath.sin(t);
    }

    /** The GARDEN corner pose (RED, square on) into {@code out3}: front on the red wall, left on the audience wall. */
    public static void redGardenCorner(double railInsetM, double[] out3) {
        out3[0] = railInsetM + FRONT_M;
        out3[1] = railInsetM + HALF_WIDTH_M;
        out3[2] = Math.PI;
    }

    /**
     * One loop, step 5e (before the walls; at most one anchor update).
     *
     * @param speedMps         chassis speed (field, from the odometry)
     * @param fwdCmd           last loop's robot-frame forward command (power, from {@code DriveOutputs})
     * @param leftCmd          last loop's robot-frame left command (power)
     * @param flowerDockWanted the drive is docking at a FLOWER (ShovelMachine DOCK; false until M5 wires it)
     * @return true when an anchor update was applied
     */
    public boolean process(long nowNs, Alliance alliance, double speedMps, double omegaRadPerS, double fwdCmd,
                           double leftCmd, boolean flowerDockWanted, RangeLayer rl, UpdateRecord rec) {
        lastReason = RejectReason.NONE;
        lastStation = null;
        rec.clear();
        rec.source = UpdateRecord.SOURCE_ANCHOR;
        if (!rl.seeded()) {
            return false;
        }
        boolean blue = alliance == Alliance.BLUE;
        double x = rl.bestX();
        double y = rl.bestY();
        double h = rl.bestH();
        double rx = blue ? size - x : x;
        double ry = blue ? size - y : y;
        double rh = blue ? Angles.normalize(h + Math.PI) : h;
        double off = Angles.error(Math.PI, rh);
        boolean stalled = speedMps < params.stallSpeedMps;
        if (flowerDockWanted) {
            lastStation = Station.FLOWER_DOCK;
            if (!params.flowerDockEnabled || !params.enabled) {
                return refuse(RejectReason.ANCHORS_DISABLED, Station.FLOWER_DOCK, rec);
            }
            // a FLOWER dock anchor needs the dock stop of SHOVEL-SPEC-v2 [VERIFY SHOVEL-v2]: not built in M3
            return refuse(RejectReason.ANCHORS_DISABLED, Station.FLOWER_DOCK, rec);
        }
        double contactX = inset + FRONT_M;
        boolean nearX = Math.abs(rx - contactX) <= params.windowM;
        boolean gardenNear = nearX && Math.abs(ry - (inset + HALF_WIDTH_M)) <= params.windowM;
        double lzMin = FieldConfig.ZONE_LOADING_RED_Y_MIN_M + params.loadingMarginM;
        double lzMax = FieldConfig.ZONE_LOADING_RED_Y_MAX_M - params.loadingMarginM;
        boolean lzNear = nearX && ry >= lzMin && ry <= lzMax;
        boolean pushFront = fwdCmd >= params.pushMin;
        boolean pushLeft = leftCmd >= params.pushMin;
        // re-arm a station the robot left
        if (!gardenNear) {
            fired[Station.GARDEN_CORNER.ordinal()] = false;
            timing[Station.GARDEN_CORNER.ordinal()] = false;
        }
        if (!lzNear) {
            fired[Station.LOADING_ZONE.ordinal()] = false;
            timing[Station.LOADING_ZONE.ordinal()] = false;
        }
        Station s = gardenNear ? Station.GARDEN_CORNER : lzNear ? Station.LOADING_ZONE : null;
        if (s == null) {
            // stalled and pushing, but not at any station
            if (stalled && pushFront) {
                if (!pushTiming) {
                    pushTiming = true;
                    pushSinceNs = nowNs;
                }
                if ((nowNs - pushSinceNs) * 1e-9 >= params.stallS) {
                    return refuse(RejectReason.NOT_AT_STATION, null, rec);
                }
            } else {
                pushTiming = false;
            }
            return false;
        }
        pushTiming = false;
        lastStation = s;
        int i = s.ordinal();
        if (!params.enabled) {
            timing[i] = false;
            return refuse(RejectReason.ANCHORS_DISABLED, s, rec);
        }
        if (Math.abs(off) > params.headingWindowRad) {
            timing[i] = false;
            return refuse(RejectReason.HEADING_OFF, s, rec);
        }
        boolean pushing = pushFront && (s != Station.GARDEN_CORNER || pushLeft);
        if (!stalled || !pushing) {
            timing[i] = false;
            return refuse(RejectReason.NOT_STALLED, s, rec);
        }
        if (fired[i]) {
            return refuse(RejectReason.ALREADY_FIRED, s, rec);
        }
        if (!timing[i]) {
            timing[i] = true;
            sinceNs[i] = nowNs;
            turnStill[i] = true;
        }
        turnStill[i] &= Math.abs(omegaRadPerS) < params.stillTurnRadPerS;
        if ((nowNs - sinceNs[i]) * 1e-9 < params.stallS) {
            return refuse(RejectReason.NOT_STALLED, s, rec);
        }
        fired[i] = true;
        rec.face = i;
        gate.set(Double.POSITIVE_INFINITY, RejectReason.NONE, params.chiLimit, RejectReason.INCONSISTENT);
        boolean ok;
        if (s == Station.GARDEN_CORNER) {
            boolean fixHeading = turnStill[i] && Math.abs(off) <= params.headingFixMaxRad;
            double t = fixHeading ? 0.0 : off;
            double zx = inset + centerFromPlaneM(FRONT_M, HALF_WIDTH_M, t);
            double zy = inset + centerFromPlaneM(HALF_WIDTH_M, HALF_LENGTH_M, t);
            double fx = blue ? size - zx : zx;
            double fy = blue ? size - zy : zy;
            double v = params.sigmaM * params.sigmaM;
            r4[0] = v;
            r4[1] = 0.0;
            r4[2] = 0.0;
            r4[3] = v;
            ok = rl.update2(fx - x, fy - y, r4, 0.0, 0.0, gate, rec);
            rec.z = fx;
            rec.z2 = fy;
            if (ok && fixHeading) {
                double target = blue ? 0.0 : Math.PI;
                rl.update1(Angles.normalize(target - rl.bestH()), 0.0, 0, 0, 1,
                        params.sigmaHeadingRad * params.sigmaHeadingRad, gate, rec);
                rec.dof = 3;
            }
        } else {
            double zx = inset + centerFromPlaneM(FRONT_M, HALF_WIDTH_M, off);
            double fx = blue ? size - zx : zx;
            ok = rl.update1(fx, x, 1.0, 0, 0, params.sigmaM * params.sigmaM, gate, rec);
            rec.z = fx;
        }
        rec.source = UpdateRecord.SOURCE_ANCHOR;
        rec.face = i;
        if (ok) {
            updates++;
            lastReason = RejectReason.NONE;
        } else {
            lastReason = rec.reason;
        }
        return ok;
    }

    private boolean refuse(RejectReason r, Station s, UpdateRecord rec) {
        lastReason = r;
        lastStation = s;
        rec.face = s == null ? -1 : s.ordinal();
        rec.reject(r);
        return false;
    }
}
