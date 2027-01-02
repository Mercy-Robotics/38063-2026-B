package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.io.IndexerInputs;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;

/**
 * The lane roller, the gate crank servo, the escapement servo, and the two ball sensors. S1 (color) gives the type
 * only, by majority vote over a pass; S2 (the break-beam at the gate) is the count authority. {@link #read} makes
 * debounced edges and votes, and {@link #apply} writes the outputs. A non-finite reading is missing.
 */
public final class Indexer {
    /** S1 sees a ball closer than this (mm). */
    public double s1PresentMm = 40.0;
    /** This many failed S1 reads in a row are skipped; after them the lane reads empty. */
    public int s1LostReads = 3;
    private int lostReads;
    /** S2 must read blocked this long to count as blocked (s). MEASURE */
    public double s2RiseS = 0.004;
    /** S2 must read clear this long to count as clear (s). MEASURE */
    public double s2FallS = 0.006;
    /** The roller's free speed at full power (counts/s). VERIFY */
    public double freeCountsPerS = 1620.0 / 60.0 * 103.8;
    /** The escapement servo's programmed range (deg). VERIFY */
    public double escServoDegPerUnit = 355.0;
    /** The servo position with the pads on the open stop. MEASURE */
    public double escOpenStopServoPos = 0.5;
    /** +1 or -1 from open toward clamped. VERIFY */
    public double escServoSign = 1.0;

    private static final String[] NAMES = {"Escapement.OPEN_STOP_SERVO_POS", "Escapement.SERVO_SIGN"};
    private final Tunables tunables = new Tunables(NAMES);
    private final KineticMechanismControl ctl;
    public final ColorClassifier colors = new ColorClassifier();

    private boolean s2Raw;
    private boolean s2;
    private double s2ChangeS = Double.NaN;
    private double s2LastReadS = Double.NaN;
    /** The loop in which the level now debounced was first seen: it changed at any time in that loop (s). */
    private double s2SeenLoopS;
    private double s2SeenAgeS;
    private boolean s2Rising;
    private boolean s2Falling;
    /** An S2 edge this soon after a reverse is the lane pulling the ball back (s). */
    private static final double REVERSE_TAIL_S = 0.1;
    private boolean reversing;
    private double reversedS = Double.NEGATIVE_INFINITY;
    private boolean s1Present;
    private boolean s1PassStart;
    private boolean s1PassEnd;
    private int votePollen;
    private int voteOwn;
    private int voteOpp;
    private int voteSamples;
    private BallType lastSampleType = BallType.UNKNOWN;
    private boolean freshSampleThisLoop;

    public static Indexer create(KineticPort port) {
        return new Indexer(port.mechanismControl("Indexer", KineticMechanismControl.Type.ROLLER));
    }

    public Indexer(KineticMechanismControl ctl) {
        this.ctl = ctl != null ? ctl : new KineticMechanismControl("Indexer", KineticMechanismControl.Type.ROLLER);
        this.ctl.units("ticks").maxPower(1.0);
    }

    public void fill(TuningView v) {
        if (tunables.use(v)) {
            escOpenStopServoPos = tunables.get(0, escOpenStopServoPos);
            escServoSign = tunables.getInt(1, (int) escServoSign) < 0 ? -1.0 : 1.0;
        }
    }

    /** Step 9. */
    public void read(IndexerInputs in, Alliance alliance, double tS) {
        read(in, alliance, tS, true);
    }

    /** {@code s2Read}: S2 was read this loop; without that its last level proves nothing and its debounce starts over. */
    public void read(IndexerInputs in, Alliance alliance, double tS, boolean s2Read) {
        s2Rising = false;
        s2Falling = false;
        s1PassStart = false;
        s1PassEnd = false;
        freshSampleThisLoop = false;
        // the level must hold for its debounce time
        boolean raw = in.s2Blocked;
        if (reversing) {
            reversedS = tS;
        }
        if (!s2Read || raw != s2Raw || Double.isNaN(s2ChangeS)) {
            s2Raw = raw;
            s2ChangeS = tS;
            s2SeenLoopS = Double.isNaN(s2LastReadS) ? 0.0 : tS - s2LastReadS;
        }
        if (s2Read) {
            s2LastReadS = tS;
        }
        s2SeenAgeS = tS - s2ChangeS;
        if (s2Raw != s2 && tS - s2ChangeS >= (s2Raw ? s2RiseS : s2FallS) - 1e-9) {
            s2 = s2Raw;
            s2Rising = s2;
            s2Falling = !s2 && tS - reversedS > REVERSE_TAIL_S;
        }
        double d = in.s1DistMm;
        // a failed read (NaN, or 0 mm) is no reading: it must not end or start a pass
        if (in.s1Fresh) {
            lostReads = d > 0.0 ? 0 : lostReads + 1;
        }
        boolean fresh = in.s1Fresh && (d > 0.0 || lostReads > s1LostReads);
        boolean present = fresh && d > 0.0 && d < s1PresentMm;
        if (fresh) {
            if (present && !s1Present) {
                s1PassStart = true;
                votePollen = 0;
                voteOwn = 0;
                voteOpp = 0;
                voteSamples = 0;
            } else if (!present && s1Present) {
                s1PassEnd = true;
            }
            s1Present = present;
            if (present) {
                lastSampleType = colors.classifyRgb(in.s1Red, in.s1Green, in.s1Blue, alliance);
                freshSampleThisLoop = true;
                voteSamples++;
                if (lastSampleType == BallType.POLLEN) {
                    votePollen++;
                } else if (lastSampleType == BallType.OWN_NECTAR) {
                    voteOwn++;
                } else if (lastSampleType == BallType.OPPONENT_NECTAR) {
                    voteOpp++;
                }
            }
        }
    }

    /**
     * The strict-majority type of the pass so far, else UNKNOWN. An opponent NECTAR wins any tie (G408: rejecting is
     * the safe side).
     */
    public BallType vote() {
        if (voteSamples == 0) {
            return BallType.UNKNOWN;
        }
        if (voteOpp > 0 && voteOpp >= voteOwn && voteOpp >= votePollen) {
            return BallType.OPPONENT_NECTAR;
        }
        if (votePollen * 2 > voteSamples) {
            return BallType.POLLEN;
        }
        if (voteOwn * 2 > voteSamples) {
            return BallType.OWN_NECTAR;
        }
        return BallType.UNKNOWN;
    }

    /** Step 11: the roller and the gate. */
    public void apply(IndexerInputs in, double rollerPower, double gatePower, double batteryV, double dtS,
                      IndexerOutputs out) {
        ctl.power(Double.isNaN(rollerPower) ? 0.0 : rollerPower);
        out.rollerPower = out.limited(ctl.update(in.rollerCounts, in.rollerCountsPerS, batteryV, dtS));
        reversing = out.rollerPower < 0.0;
        out.gatePower = Double.isNaN(gatePower) ? 0.0 : Math.max(-1.0, Math.min(1.0, gatePower));
        out.s1Enabled = true;
    }

    /** Step 11: the pad angle (rad from the open stop). A non-finite angle sends nothing. */
    public void applyEscapement(double padRad, IndexerOutputs out) {
        boolean ok = !Double.isNaN(padRad) && !Double.isInfinite(padRad);
        out.escapementCommanded = ok;
        if (ok) {
            out.escapementPos = escapementServoPos(Math.toDegrees(padRad));
        }
    }

    /** The servo position for a pad angle (deg from the open stop), clamped to 0..1. */
    public double escapementServoPos(double padDeg) {
        double p = escOpenStopServoPos + escServoSign * padDeg / escServoDegPerUnit;
        return Math.max(0.0, Math.min(1.0, p));
    }

    /** counts/s, magnitude */
    public double expectedSpeed(double power) {
        return Math.abs(power) * freeCountsPerS;
    }

    public boolean s2Blocked() {
        return s2;
    }

    public boolean s2Rising() {
        return s2Rising;
    }

    /** How long ago this level was first read (s). */
    public double s2SeenAgeS() {
        return s2SeenAgeS;
    }

    /** The loop that first read it (s): the edge came at any time in it. */
    public double s2SeenLoopS() {
        return s2SeenLoopS;
    }

    /** A ball left the column forward: not one the lane pulled back off S2. */
    public boolean s2Falling() {
        return s2Falling;
    }

    public boolean s1Present() {
        return s1Present;
    }

    public boolean s1PassStart() {
        return s1PassStart;
    }

    public boolean s1PassEnd() {
        return s1PassEnd;
    }

    public BallType lastSampleType() {
        return lastSampleType;
    }

    public boolean freshSampleThisLoop() {
        return freshSampleThisLoop;
    }

    public int voteSamples() {
        return voteSamples;
    }

    public KineticMechanismControl control() {
        return ctl;
    }
}
