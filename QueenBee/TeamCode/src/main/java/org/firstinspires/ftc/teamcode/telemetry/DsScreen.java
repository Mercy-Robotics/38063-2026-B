package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.GyroGuard;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.shot.FireReason;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.DriverIntent;
import org.firstinspires.ftc.teamcode.teleop.TargetPicker;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;

/**
 * The Driver Station screen of the TeleOps, rebuilt at {@link #RATE_HZ}. After PLAY: mode, alliance, and time left; the
 * balls; the shot; the position; the LT preview or the pick; the newest alert or the endgame line. In INIT: the picks,
 * the gyro, the turret zero, the shot surface, and every {@code DISABLE_} switch that is on. No allocation after
 * construction.
 */
public final class DsScreen {
    public static final double RATE_HZ = 5.0;
    /** Lines after PLAY. */
    public static final int PLAY_LINES = 7;
    /** The loop line covers this long (s). */
    private static final double LOOP_WINDOW_S = 3.0;
    /** The Pit switches that the INIT screen names when they are on. */
    private static final String[] DISABLES = {
        "DISABLE_FORCED_PARK", "DISABLE_LIFT", "DISABLE_SHOVEL", "DISABLE_WEBCAM", "DISABLE_INTAKE",
        "DISABLE_INDEXER", "DISABLE_SHOOTER", "DISABLE_TURRET", "DISABLE_HOOD"
    };
    /** More DISABLE_ switches than this are only counted. */
    public static final int MAX_DISABLE_NAMES = 4;

    /** What the screen shows; tests fill it directly. */
    public static final class In {
        public boolean init = true;
        public TeleOpMode mode = TeleOpMode.AUTO_SCORE;
        public Alliance alliance = Alliance.RED;
        /** TeleOp time left (s; NaN: not running). */
        public double timeLeftS = Double.NaN;
        /** Null before the first loop. */
        public SuperState sup;
        /** The loop period over the last full window (ms; NaN: none yet). */
        public double loopAvgMs = Double.NaN;
        public double loopWorstMs;
        /** The first reason that blocks the shot, or null. */
        public boolean shotReady;
        public String fireReason;
        /** Seeded and not LOST. */
        public boolean positionKnown;
        public double fixAgeS = Double.POSITIVE_INFINITY;
        public String ltText = "nothing near";
        public String pickText;
        /** An alert beats the endgame line. */
        public CharSequence alert;
        public CharSequence endgame;
        public String startChoice = "NONE";
        /** AUTO or this INIT picked the alliance. */
        public boolean allianceChosen;
        /** The turret zero confirm was refused: AUTO's zero is kept. */
        public boolean keptTurretZero;
        /** The forced park will drive the robot at the end of this OpMode. */
        public boolean forcedPark;
        /** The ball count entered in INIT (-1: none). */
        public int countEntry = -1;
        /** Null shows "Gyro: --". */
        public GyroGuard gyro;
        public String surface;
        public final String[] disabled = new String[16];
        public int disableCount;

        public void addDisabled(String name) {
            if (disableCount < disabled.length) {
                disabled[disableCount++] = name;
            }
        }
    }

    private final In in = new In();
    private final StringBuilder sb = new StringBuilder(640);
    private final TuningView view;
    private final int[] disableSlots = new int[DISABLES.length];
    private CharSequence alert;
    private Superstructure machines;
    private boolean allianceFromAuto;
    private double nextS = Double.NEGATIVE_INFINITY;
    private double loopSumS;
    private double loopMaxS;
    private int loops;
    public DsScreen(TuningView view) {
        this.view = view;
        for (int i = 0; i < DISABLES.length; i++) {
            disableSlots[i] = view == null ? -1 : view.slotOf("Pit." + DISABLES[i], 0);
        }
    }

    public In in() {
        return in;
    }

    public void setGyro(GyroGuard g) {
        in.gyro = g;
    }

    /** The machines whose refusals the screen names; null without them. */
    public void setSuperstructure(Superstructure m) {
        machines = m;
    }

    public void setAllianceFromAuto(boolean picked) {
        allianceFromAuto = picked;
    }

    public void setSurface(String s) {
        in.surface = s;
    }

    /** The newest alert (or null); an assist's refusal comes first. */
    public void setAlert(CharSequence a) {
        alert = a;
    }

    /** What is wrong with the lift's zero; null when nothing is, or without the machines. */
    public static String liftLine(Superstructure m) {
        if (m == null) {
            return null;
        }
        return m.lift.noCounts() ? "LIFT zero refused: no encoder counts, check cable"
                : m.lift.provisional() ? "LIFT zero not checked: bail not at STOW, no raise" : null;
    }

    /** Fills {@link #in()}, then rebuilds the text when due. Returns true when it did. */
    public boolean update(TeleOpProgram p, Inputs inputs, RobotState s, LoopContext ctx) {
        DriverIntent intent = p.intent();
        In d = in;
        d.init = inputs.match.phase == MatchInputs.Phase.INIT;
        d.mode = intent.mode();
        d.alliance = intent.alliance();
        d.sup = s.sup;
        loop(ctx.dtS);
        double end = intent.forcedPark().teleEndS();
        d.timeLeftS = Double.isNaN(end) ? Double.NaN : end - ctx.tS;
        d.shotReady = (s.sup.ledFlags & SuperState.LED_SHOT_READY) != 0;
        FireReason fr = FireReason.of(s.fire.firstCode);
        d.fireReason = fr == null ? null
                : fr == FireReason.GATE_FAULT ? "GATE_FAULT: gate stuck or no ball, Y to retry" : fr.name();
        d.positionKnown = s.poseValid && s.loc.trust != Trust.LOST;
        d.fixAgeS = s.loc.fixAgeS;
        TargetPicker.Target pick = intent.picker().pick();
        d.pickText = pick == null ? null : pick.label;
        Assists a = intent.assists();
        d.ltText = a.ltText();
        Assists.Refusal ref = a.refusal();
        CharSequence line = intent.forcedPark().line();
        d.endgame = line.length() > 0 ? line : null;
        // the lift line stays until a re-zero, so it yields to every alert and to the park line
        d.alert = ref != Assists.Refusal.NONE ? ref.alert
                : alert == null && d.endgame == null && liftLine(machines) != null ? liftLine(machines) : alert;
        d.allianceChosen = allianceFromAuto || intent.allianceSet();
        d.keptTurretZero = machines != null && machines.zero.keptCarry();
        d.forcedPark = !intent.forcedPark().disabled();
        d.startChoice = intent.startChoice().label();
        d.countEntry = intent.countEntry();
        d.disableCount = 0;
        for (int i = 0; i < DISABLES.length; i++) {
            if (disableSlots[i] >= 0 && view.getBoolean(disableSlots[i])) {
                d.addDisabled(DISABLES[i]);
            }
        }
        return update(ctx.tS);
    }

    /** One loop period (s); every full window replaces the average and the worst. */
    void loop(double dtS) {
        if (!(dtS > 0.0)) {
            return;
        }
        loopSumS += dtS;
        loopMaxS = Math.max(loopMaxS, dtS);
        loops++;
        if (loopSumS >= LOOP_WINDOW_S) {
            in.loopAvgMs = 1000.0 * loopSumS / loops;
            in.loopWorstMs = 1000.0 * loopMaxS;
            loopSumS = 0.0;
            loopMaxS = 0.0;
            loops = 0;
        }
    }

    /** Rebuilds the text when due. Returns true when it did. */
    public boolean update(double tS) {
        if (tS < nextS) {
            return false;
        }
        nextS = tS + 1.0 / RATE_HZ;
        sb.setLength(0);
        if (in.init) {
            buildInit();
        } else {
            buildPlay();
        }
        return true;
    }

    private void newLine() {
        if (sb.length() > 0) {
            sb.append('\n');
        }
    }

    private void buildPlay() {
        newLine();
        sb.append(in.mode.name()).append("  ").append(in.alliance.name()).append("  ");
        time(in.timeLeftS);
        newLine();
        sb.append("Balls ");
        SuperState s = in.sup;
        if (s == null) {
            sb.append("?");
        } else {
            s.queue.appendLetters(sb);
            sb.append("  ");
            if (s.countKnown) {
                sb.append(s.heldCount).append("/4");
            } else {
                sb.append("count ?");
            }
        }
        newLine();
        if (s != null && (s.ledFlags & SuperState.LED_GATE_RETRIES_SPENT) != 0) {
            sb.append("GATE FAULT: 2 automatic retries used");
        } else if (s != null && s.gateLetGo) {
            sb.append("GATE OPEN: let go to load, the wheel stops first");
        } else if (s != null && (s.ledFlags & SuperState.LED_GATE_WAIT) != 0) {
            sb.append("GATE OPEN: wheel stopping");
        } else if (in.shotReady) {
            sb.append("SHOT READY");
        } else {
            sb.append("Shot: ").append(in.fireReason == null ? "waiting" : in.fireReason);
        }
        newLine();
        sb.append("Position ").append(in.positionKnown ? "KNOWN" : "UNKNOWN");
        if (in.fixAgeS < 1e6) {
            sb.append(", fix ");
            GyroGuard.appendFixed(sb, in.fixAgeS, 1);
            sb.append(" s ago");
        } else {
            sb.append(", no fix yet");
        }
        newLine();
        if (in.pickText != null) {
            sb.append("PICK: ").append(in.pickText);
        } else {
            sb.append("LT: ").append(in.ltText == null ? "nothing near" : in.ltText);
        }
        newLine();
        if (present(in.alert)) {
            sb.append(in.alert);
        } else if (present(in.endgame)) {
            sb.append(in.endgame);
        } else {
            sb.append("OK");
        }
        newLine();
        sb.append("Loop ");
        if (Double.isNaN(in.loopAvgMs)) {
            sb.append("--");
        } else {
            sb.append(Math.round(in.loopAvgMs)).append(" ms, worst ").append(Math.round(in.loopWorstMs));
        }
    }

    private void buildInit() {
        newLine();
        sb.append("INIT  ").append(in.mode.name()).append("  ").append(in.alliance.name());
        if (!in.allianceChosen) {
            newLine();
            sb.append("NO ALLIANCE PICKED: D-pad left RED, right BLUE");
        }
        newLine();
        sb.append("Start: ").append(in.startChoice).append("  Balls: ");
        if (in.countEntry >= 0) {
            sb.append(in.countEntry);
        } else {
            sb.append("not entered");
        }
        newLine();
        if (in.gyro != null) {
            in.gyro.statusLine(sb);
        } else {
            sb.append("Gyro: --");
        }
        newLine();
        sb.append("Turret zero: ");
        SuperState s = in.sup;
        if (s == null) {
            sb.append("--");
        } else {
            sb.append(s.zero.name());
            if (s.zero == SuperState.Zero.UNCONFIRMED) {
                sb.append(" (hold RS 1 s on the LEFT stop)");
            }
            if (s.turretUntagged) {
                sb.append(in.init ? " (set by hand, no tag yet)" : " - TURRET NOT CHECKED BY A TAG");
            }
            if (s.turretZeroWrong && !in.init) {
                sb.append(" - the start zero was WRONG");
            }
            if (in.keptTurretZero) {
                sb.append(" (AUTO's kept. If on LEFT stop: STOP, INIT)");
            }
        }
        if (s != null && s.gatePhaseRad > 0.0) {
            newLine();
            sb.append("Gate not closed: check the finger by eye");
        }
        newLine();
        sb.append("Surface: ").append(in.surface == null ? "--" : in.surface);
        newLine();
        sb.append(in.forcedPark ? "Forced park ON: drives itself at the end" : "Forced park OFF: park by hand");
        if (in.disableCount > 0) {
            newLine();
            sb.append("OFF: ");
            int n = Math.min(in.disableCount, MAX_DISABLE_NAMES);
            for (int i = 0; i < n; i++) {
                if (i > 0) {
                    sb.append(", ");
                }
                sb.append(in.disabled[i]);
            }
            if (in.disableCount > n) {
                sb.append(" +").append(in.disableCount - n);
            }
        }
        if (present(in.alert)) {
            newLine();
            sb.append(in.alert);
        }
    }

    private static boolean present(CharSequence c) {
        return c != null && c.length() > 0;
    }

    private void time(double leftS) {
        if (Double.isNaN(leftS) || Double.isInfinite(leftS)) {
            sb.append("-:--");
            return;
        }
        int t = (int) Math.ceil(Math.max(0.0, leftS));
        int m = t / 60;
        int sec = t % 60;
        sb.append(m).append(':');
        if (sec < 10) {
            sb.append('0');
        }
        sb.append(sec);
    }

    /** The screen text (valid until the next rebuild). */
    public CharSequence text() {
        return sb;
    }
}
