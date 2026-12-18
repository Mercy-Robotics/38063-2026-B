package org.firstinspires.ftc.teamcode.sim.autonomy;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.sim.ball.IntakeCapture;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.firstinspires.ftc.teamcode.sim.world.SimArena;

/**
 * The autonomy sims' contact judge (AUTONOMY.md 12.2): per loop, our true footprint (a square of half side
 * {@code IntakeCapture.HALF_LENGTH_M}, turned with the heading) against
 * <ul>
 *   <li>the four legs of the one HIVE frame (49.46 x 38.95 in, centered, manual 9.6; 2 in legs): <b>G417</b> episodes on
 *   the true frame (the ball referee's {@code onHiveLeg} places legs per HIVE piece, see the lane C report);</li>
 *   <li>every arena robot (its square): a <b>contact</b> episode, <b>started by us</b> when our move this loop against
 *   where it stood last loop already overlaps (and, if its own move did too, we closed faster); a <b>pin</b> (G421, ours) is a contact we started
 *   that lasts longer than {@link #PIN_S}. {@link #longestContactS} counts every contact, a box that follows us
 *   included.</li>
 * </ul>
 * Oriented squares by the separating-axis test.
 */
public final class ContactJudge {
    /** The G421 pin limit (s). */
    public static final double PIN_S = 3.0;
    static final double HALF = IntakeCapture.HALF_LENGTH_M;
    static final double LEG = FieldConfig.HIVE_LEG_SIZE_M;
    static final double LEG_X = FieldConfig.HIVE_FRAME_WIDTH_M / 2.0 - LEG / 2.0;
    static final double LEG_Y = FieldConfig.HIVE_FRAME_DEPTH_M / 2.0 - LEG / 2.0;

    /** A machine drive (an assist, the forced park, the autonomy) owns a contact it drove for at least this long (s). */
    public static final double MACHINE_OWN_S = 0.3;

    public int hiveEpisodes;
    /** HIVE episodes that started with a machine drive in charge for {@link #MACHINE_OWN_S} or more. */
    public int hiveByMachine;
    private double machineSinceS = Double.NaN;
    public int contacts;
    public int contactsByUs;
    /** Contacts started by us with a machine drive in charge for {@link #MACHINE_OWN_S} or more. */
    public int contactsByMachine;
    public int pins;
    public double longestContactS;
    private boolean onLeg;
    private final boolean[] inContact = new boolean[8];
    private final double[] contactSinceS = new double[8];
    private final boolean[] pinned = new boolean[8];
    private final boolean[] ours = new boolean[8];
    /** The longest contact we started (s). */
    public double longestOurContactS;
    private final double[] lastAx = new double[8];
    private final double[] lastAy = new double[8];
    private final double[] lastAh = new double[8];
    private double lastX = Double.NaN;
    private double lastY = Double.NaN;
    private double lastH = Double.NaN;
    private double lastS = Double.NaN;

    /** One loop with the autonomy in charge the whole time. */
    public void step(double x, double y, double h, SimArena arena, double tS) {
        step(x, y, h, arena, tS, true);
    }

    /** One loop: our truth pose at match time {@code tS}; {@code machine}: a machine drive is in charge this loop. */
    public void step(double x, double y, double h, SimArena arena, double tS, boolean machine) {
        if (!machine) {
            machineSinceS = Double.NaN;
        } else if (Double.isNaN(machineSinceS)) {
            machineSinceS = tS;
        }
        boolean owned = machine && tS - machineSinceS >= MACHINE_OWN_S - 1e-9;
        double dt = Double.isNaN(lastS) ? 0.0 : tS - lastS;
        double vx = dt > 0 ? (x - lastX) / dt : 0.0;
        double vy = dt > 0 ? (y - lastY) / dt : 0.0;
        boolean leg = false;
        double mid = FieldFrames.HALF_M;
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sy = -1; sy <= 1; sy += 2) {
                if (overlap(x, y, h, HALF, mid + sx * LEG_X, mid + sy * LEG_Y, 0.0, LEG / 2.0)) {
                    leg = true;
                }
            }
        }
        if (leg && !onLeg) {
            hiveEpisodes++;
            if (owned) {
                hiveByMachine++;
            }
        }
        onLeg = leg;
        for (int i = 0; i < arena.agentCount() && i < inContact.length; i++) {
            SimAgent a = arena.agent(i);
            boolean c = overlap(x, y, h, HALF, a.xM, a.yM, a.headingRad, a.halfSideM);
            double avx = dt > 0 && !Double.isNaN(lastAx[i]) ? (a.xM - lastAx[i]) / dt : 0.0;
            double avy = dt > 0 && !Double.isNaN(lastAy[i]) ? (a.yM - lastAy[i]) / dt : 0.0;
            if (c && !inContact[i]) {
                contacts++;
                contactSinceS[i] = tS;
                pinned[i] = false;
                // who closed the gap: our move against where they were, or their move against where we were (both:
                // the faster closer); a first loop with no history counts as ours
                boolean usMoved = Double.isNaN(lastX) || Double.isNaN(lastAx[i])
                        || overlap(x, y, h, HALF, lastAx[i], lastAy[i], lastAh[i], a.halfSideM);
                boolean theyMoved = !Double.isNaN(lastX) && !Double.isNaN(lastAx[i])
                        && overlap(lastX, lastY, lastH, HALF, a.xM, a.yM, a.headingRad, a.halfSideM);
                double ux = a.xM - x;
                double uy = a.yM - y;
                double d = Math.hypot(ux, uy);
                if (d > 1e-9) {
                    ux /= d;
                    uy /= d;
                }
                double ourV = vx * ux + vy * uy;
                double theirV = -(avx * ux + avy * uy);
                ours[i] = usMoved && (!theyMoved || ourV >= theirV);
                if (ours[i]) {
                    contactsByUs++;
                    if (owned) {
                        contactsByMachine++;
                    }
                }
            }
            if (c) {
                double len = tS - contactSinceS[i];
                longestContactS = Math.max(longestContactS, len);
                if (ours[i]) {
                    longestOurContactS = Math.max(longestOurContactS, len);
                }
                if (len > PIN_S && !pinned[i] && ours[i]) {
                    pinned[i] = true;
                    pins++;
                }
            }
            inContact[i] = c;
            lastAx[i] = a.xM;
            lastAy[i] = a.yM;
            lastAh[i] = a.headingRad;
        }
        lastX = x;
        lastY = y;
        lastH = h;
        lastS = tS;
    }

    /** Two oriented squares overlap (separating axes: the two frames' axes). */
    static boolean overlap(double x0, double y0, double h0, double s0, double x1, double y1, double h1, double s1) {
        double dx = x1 - x0;
        double dy = y1 - y0;
        double[] axes = {h0, h0 + Math.PI / 2, h1, h1 + Math.PI / 2};
        for (double ax : axes) {
            double ux = Math.cos(ax);
            double uy = Math.sin(ax);
            double r0 = s0 * (Math.abs(Math.cos(h0 - ax)) + Math.abs(Math.sin(h0 - ax)));
            double r1 = s1 * (Math.abs(Math.cos(h1 - ax)) + Math.abs(Math.sin(h1 - ax)));
            if (Math.abs(dx * ux + dy * uy) > r0 + r1) {
                return false;
            }
        }
        return true;
    }

    public ContactJudge() {
        java.util.Arrays.fill(lastAx, Double.NaN);
        java.util.Arrays.fill(lastAy, Double.NaN);
    }

    @Override
    public String toString() {
        return "HIVE legs " + hiveEpisodes + " (machine " + hiveByMachine + "), contacts " + contacts + " (by us "
                + contactsByUs + ", machine " + contactsByMachine + "), pins " + pins
                + ", longest contact " + String.format(java.util.Locale.ROOT, "%.2f s", longestContactS);
    }
}
