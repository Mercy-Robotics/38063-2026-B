package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.io.IndexerInputs;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/**
 * The indexer (KINETIC-PLAN.md 11.1; ARCHITECTURE.md 6.2 and 10.2): the lane roller (EH motor 3, a Kinetic
 * {@code ROLLER} in power mode, its encoder velocity published for {@code JamWatch}), the gate crank servo (CH servo 3,
 * driven by {@code GateCrank}), the escapement Axon (CH servo 4 through SPM 4, driven by {@code Escapement}), and the two
 * ball sensors:
 * <ul>
 *   <li><b>S1</b> (Color V3 on I2C 1) gives the <b>type only</b> (POLLEN, own or opponent NECTAR, or UNKNOWN), by a
 *       majority vote over the fresh samples taken while a ball is close ({@link #s1PresentMm});</li>
 *   <li><b>S2</b> (the break-beam at the gate, digital 3) is the <b>count authority</b>, debounced with separate rising
 *       and falling times sized from measured pulses ({@link #s2RiseS}, {@link #s2FallS}) [MEASURE on the bench].</li>
 * </ul>
 * {@link #read} turns the logged inputs into debounced edges and votes; {@link #apply} writes the outputs. A
 * non-finite reading is missing (G24). Allocation-free per loop apart from the Kinetic {@code update} allowance.
 */
@PortedFrom("skeleton:logic/indexer/IndexerLogic.java")
public final class Indexer {
    // ------------------------------------------------------------------------------------------- tunables (Index.*)
    /** S1 sees a ball closer than this (mm) [TUNE]. */
    public double s1PresentMm = 40.0;
    /** S2 must read blocked this long to count as blocked (s) [MEASURE]. */
    public double s2RiseS = 0.004;
    /** S2 must read clear this long to count as clear (s) [MEASURE]. */
    public double s2FallS = 0.010;
    /** The roller's free speed at full power (counts/s) for the jam watch's expected speed [VERIFY]. */
    public double freeCountsPerS = 1620.0 / 60.0 * 103.8;
    // ------------------------------------------------------------------------------------------- tunables (Escapement.*)
    /** Escapement servo degrees per position unit (the Axon's programmed range) [VERIFY]. */
    public double escServoDegPerUnit = 355.0;
    /** Escapement servo position with the pads on the open stop [MEASURE]. */
    public double escOpenStopServoPos = 0.5;
    /** +1 or -1: the escapement servo position direction from open toward clamped [VERIFY]. */
    public double escServoSign = 1.0;

    private int[] slots;
    private final KineticMechanismControl ctl;
    /** The S1 hue bands. */
    public final ColorClassifier colors = new ColorClassifier();

    // S2 debounce
    private boolean s2Raw;
    private boolean s2;
    private double s2ChangeS = Double.NaN;
    private boolean s2Rising;
    private boolean s2Falling;
    // S1 vote
    private boolean s1Present;
    private boolean s1PassStart;
    private boolean s1PassEnd;
    private int votePollen;
    private int voteOwn;
    private int voteOpp;
    private int voteSamples;
    private BallType lastSampleType = BallType.UNKNOWN;
    private boolean freshSampleThisLoop;

    /** The robot's {@code Indexer}: its control from {@code KineticPort.mechanismControl("Indexer", ROLLER)}. */
    public static Indexer create(KineticPort port) {
        return new Indexer(port.mechanismControl("Indexer", KineticMechanismControl.Type.ROLLER));
    }

    public Indexer(KineticMechanismControl ctl) {
        this.ctl = ctl != null ? ctl : new KineticMechanismControl("Indexer", KineticMechanismControl.Type.ROLLER);
        this.ctl.units("ticks").maxPower(1.0);
    }

    /** {@code Index.S1_PRESENT_MM} is a CORE handoff (start value until it lands). */
    private static final String[] NAMES = {"Index.S2_RISE_S", "Index.S2_FALL_S", "Index.S1_PRESENT_MM",
            "Escapement.SERVO_DEG_PER_UNIT", "Escapement.OPEN_STOP_SERVO_POS", "Escapement.SERVO_SIGN"};

    public void bind(TuningView v) {
        slots = Superstructure.slots(v, NAMES);
        colors.bind(v);
    }

    public void fill(TuningView v) {
        if (slots == null || v == null) {
            return;
        }
        s2RiseS = Superstructure.read(v, slots[0], s2RiseS);
        s2FallS = Superstructure.read(v, slots[1], s2FallS);
        s1PresentMm = Superstructure.read(v, slots[2], s1PresentMm);
        double dpu = Superstructure.read(v, slots[3], escServoDegPerUnit);
        escServoDegPerUnit = dpu > 1.0 ? dpu : escServoDegPerUnit;
        escOpenStopServoPos = Superstructure.read(v, slots[4], escOpenStopServoPos);
        escServoSign = Superstructure.readInt(v, slots[5], (int) escServoSign) < 0 ? -1.0 : 1.0;
        colors.fill(v);
    }

    /**
     * Step 9's sensor pass: S2's debounced level and edges, S1's presence, its pass start and end, and its vote.
     *
     * @param tS       loop time (s)
     * @param stale    the indexer's inputs are stale (EH_LOST for the roller; S1 and S2 are on the CH and stay)
     */
    public void read(IndexerInputs in, Alliance alliance, double tS, boolean stale) {
        s2Rising = false;
        s2Falling = false;
        s1PassStart = false;
        s1PassEnd = false;
        freshSampleThisLoop = false;
        // S2: the level must hold for its debounce time before it counts
        boolean raw = in.s2Blocked;
        if (raw != s2Raw || Double.isNaN(s2ChangeS)) {
            s2Raw = raw;
            s2ChangeS = tS;
        }
        if (s2Raw != s2 && tS - s2ChangeS >= (s2Raw ? s2RiseS : s2FallS) - 1e-9) {
            s2 = s2Raw;
            s2Rising = s2;
            s2Falling = !s2;
        }
        // S1: presence by distance; a type sample when fresh and close
        double d = in.s1DistMm;
        boolean present = in.s1Fresh && !Double.isNaN(d) && !Double.isInfinite(d) && d < s1PresentMm;
        if (in.s1Fresh) {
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
                lastSampleType = classify(in, alliance);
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

    /** One sample's type (UNKNOWN when unclear). Allocation-free. */
    public BallType classify(IndexerInputs in, Alliance alliance) {
        return colors.classifyRgb(in.s1Red, in.s1Green, in.s1Blue, alliance);
    }

    /**
     * The vote's answer for the pass so far: the most-seen type if it has a strict majority of the samples, else UNKNOWN.
     * An opponent NECTAR wins any tie with it (G408: the safe side is to reject).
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

    /**
     * Step 11: the roller through its {@code ROLLER} control (power mode, measured uncapped {@code dt}) and the gate
     * power, into {@code out}. S1 stays enabled whenever the indexer can see a ball.
     */
    public void apply(IndexerInputs in, double rollerPower, double gatePower, double batteryV, double dtS,
                      IndexerOutputs out) {
        double p = Double.isNaN(rollerPower) ? 0.0 : rollerPower;
        ctl.power(p);
        out.rollerPower = ctl.update(in.rollerCounts, in.rollerCountsPerS, batteryV, dtS);
        out.gatePower = Double.isNaN(gatePower) ? 0.0 : Math.max(-1.0, Math.min(1.0, gatePower));
        out.s1Enabled = true;
    }

    /**
     * Step 11: the escapement pad angle ({@code Escapement.commandRad}, rad from the open stop) as a servo position into
     * {@code out}; a non-finite angle sends nothing (the pads keep their last pulse).
     */
    public void applyEscapement(double padRad, IndexerOutputs out) {
        boolean ok = !Double.isNaN(padRad) && !Double.isInfinite(padRad);
        out.escapementCommanded = ok;
        out.escapementPos = ok ? escapementServoPos(Math.toDegrees(padRad)) : out.escapementPos;
    }

    /**
     * A pad angle (deg from the open stop) as a servo position, the shovel's Axon convention:
     * {@code pos = OPEN_STOP_SERVO_POS + SERVO_SIGN x deg / SERVO_DEG_PER_UNIT}, clamped to 0..1 [VERIFY on the robot].
     */
    public double escapementServoPos(double padDeg) {
        double p = escOpenStopServoPos + escServoSign * padDeg / escServoDegPerUnit;
        return Math.max(0.0, Math.min(1.0, p));
    }

    /** The expected roller speed at a power (counts/s, magnitude) for {@code JamWatch}. */
    public double expectedSpeed(double power) {
        return Math.abs(power) * freeCountsPerS;
    }

    public boolean s2Blocked() {
        return s2;
    }

    public boolean s2Rising() {
        return s2Rising;
    }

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

    /** The last fresh close sample's type (the second sample at P1 reads it). */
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
