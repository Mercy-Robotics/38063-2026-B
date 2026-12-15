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
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.DriverIntent;
import org.firstinspires.ftc.teamcode.teleop.TargetPicker;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;

/**
 * The Driver Station screen of the TeleOps (PORT-MAP.md 6.8; M5-PLAN.md 6 TELEOP): one reused {@link StringBuilder},
 * rebuilt at {@link #RATE_HZ} (5 Hz) and at most {@link #MAX_LINES} lines.
 * <ul>
 *   <li><b>After PLAY</b>, exactly {@link #PLAY_LINES} lines: 1 mode, alliance, and time left; 2 the balls (the queue
 *   letters from the mouth, P POLLEN, N own NECTAR, ? unknown, . empty) and the count; 3 SHOT READY or the first reason
 *   that blocks it; 4 Position KNOWN or UNKNOWN with the fix age; 5 the LT preview or the gamepad 2 pick; 6 the newest
 *   alert, or the endgame line.</li>
 *   <li><b>In INIT</b>: the mode and alliance, the start choice, the ball count entry, the gyro line
 *   ({@link GyroGuard#statusLine}, AUTO-SPIN: the gyro status in INIT), the turret zero, the shot surface line, every
 *   {@code DISABLE_} switch that is on, and the newest alert.</li>
 * </ul>
 * The shell calls {@link #update(TeleOpProgram, Inputs, RobotState, LoopContext)} each loop (or a test fills
 * {@link #in()} and calls {@link #update(double)}) and prints {@link #text()} when {@link #rebuilt()} says it changed. Numbers go through {@link GyroGuard#appendFixed} and {@code append(int)}: no
 * allocation after construction.
 */
public final class DsScreen {
    /** Rebuilds per second. */
    public static final double RATE_HZ = 5.0;
    /** Lines after PLAY. */
    public static final int PLAY_LINES = 6;
    /** Most lines on any screen. */
    public static final int MAX_LINES = 12;
    /** At most this many DISABLE_ switches are named on the INIT screen (the rest counted). */
    public static final int MAX_DISABLE_NAMES = 4;

    /** This loop's facts, filled in place by {@code TeleOpProgram}. */
    public static final class In {
        public boolean init = true;
        public TeleOpMode mode = TeleOpMode.AUTO_SCORE;
        public Alliance alliance = Alliance.RED;
        /** TeleOp time left (s; NaN: not running). */
        public double timeLeftS = Double.NaN;
        /** The superstructure state (the balls, the turret zero); null before the first loop. */
        public SuperState sup;
        /** Shot ready, else the first blocking reason's name (null: none known). */
        public boolean shotReady;
        public String fireReason;
        /** The pose is known (seeded and not LOST), and the last fix age (s). */
        public boolean positionKnown;
        public double fixAgeS = Double.POSITIVE_INFINITY;
        /** Line 5: "LT: " and this, or "PICK: " and the pick when one stands (null: no pick). */
        public String ltText = "nothing near";
        public String pickText;
        /** Line 6: the newest alert (null: none), else the endgame line (null: none). */
        public CharSequence alert;
        public CharSequence endgame;
        // INIT only
        public String startChoice = "NONE";
        /** The ball count entered in INIT (-1: none). */
        public int countEntry = -1;
        /** The gyro guard (null: not wired yet: "Gyro: --"). */
        public GyroGuard gyro;
        /** The shot surface line (null: none). */
        public String surface;
        /** The DISABLE_ switch names that are on (the first {@link #disableCount}). */
        public final String[] disabled = new String[16];
        public int disableCount;

        public void clearDisabled() {
            disableCount = 0;
        }

        public void addDisabled(String name) {
            if (disableCount < disabled.length) {
                disabled[disableCount++] = name;
            }
        }
    }

    private final In in = new In();
    private final StringBuilder sb = new StringBuilder(640);
    private final TuningView view;
    private final int[] disableSlots;
    private final String[] disableNames;
    private GyroGuard gyro;
    private String surface;
    private CharSequence alert;
    private double nextS = Double.NEGATIVE_INFINITY;
    private boolean rebuilt;
    private int lines;

    /** A screen without the DISABLE_ lines (tests that fill {@link #in()}). */
    public DsScreen() {
        this(null);
    }

    public DsScreen(TuningView view) {
        this.view = view;
        // every Pit.DISABLE_ switch the INIT screen names when on
        String[] all = {
            "DISABLE_FORCED_PARK", "DISABLE_LIFT", "DISABLE_SHOVEL", "DISABLE_WEBCAM", "DISABLE_INTAKE",
            "DISABLE_INDEXER", "DISABLE_SHOOTER", "DISABLE_TURRET", "DISABLE_HOOD"
        };
        int n = 0;
        int[] slots = new int[all.length];
        String[] names = new String[all.length];
        for (String name : all) {
            int sl = view == null ? -1 : view.slotOf("Pit." + name, 0);
            if (sl >= 0) {
                slots[n] = sl;
                names[n] = name;
                n++;
            }
        }
        disableSlots = java.util.Arrays.copyOf(slots, n);
        disableNames = java.util.Arrays.copyOf(names, n);
    }

    public In in() {
        return in;
    }

    /** The gyro guard for the INIT line (CORE phase B passes {@code LocalizationStep.gyroGuard()}; null: "Gyro: --"). */
    public void setGyro(GyroGuard g) {
        gyro = g;
    }

    /** The shot surface line for the INIT screen (null: none). */
    public void setSurface(String s) {
        surface = s;
    }

    /** The newest alert for line 6 (null: none); an assist's refusal comes first. */
    public void setAlert(CharSequence a) {
        alert = a;
    }

    /** Fills {@link #in()} from the TeleOp program and the shared state, then {@link #update(double)}. */
    public boolean update(TeleOpProgram p, Inputs inputs, RobotState s, LoopContext ctx) {
        DriverIntent intent = p.intent();
        In d = in;
        d.init = inputs.match.phase == MatchInputs.Phase.INIT;
        d.mode = intent.mode();
        d.alliance = intent.alliance();
        d.sup = s.sup;
        double end = intent.forcedPark().teleEndS();
        d.timeLeftS = Double.isNaN(end) ? Double.NaN : end - ctx.tS;
        d.shotReady = (s.sup.ledFlags & SuperState.LED_SHOT_READY) != 0;
        FireReason fr = FireReason.of(s.fire.firstCode);
        d.fireReason = fr == null ? null : fr.name();
        d.positionKnown = s.poseValid && s.loc.trust != Trust.LOST;
        d.fixAgeS = s.loc.fixAgeS;
        TargetPicker.Target pick = intent.picker().pick();
        d.pickText = pick == null ? null : pick.label;
        Assists a = intent.assists();
        d.ltText = a.ltText();
        Assists.Refusal ref = a.refusal();
        d.alert = ref != Assists.Refusal.NONE ? ref.alert : alert;
        CharSequence line = intent.forcedPark().line();
        d.endgame = line.length() > 0 ? line : null;
        d.startChoice = intent.startChoice().label();
        d.countEntry = intent.countEntry();
        d.gyro = gyro;
        d.surface = surface;
        d.clearDisabled();
        for (int i = 0; i < disableSlots.length; i++) {
            if (view.getBoolean(disableSlots[i])) {
                d.addDisabled(disableNames[i]);
            }
        }
        return update(ctx.tS);
    }

    /** Rebuilds the text when due (5 Hz); returns true on the loop it rebuilt. */
    public boolean update(double tS) {
        rebuilt = false;
        if (tS < nextS) {
            return false;
        }
        nextS = tS + 1.0 / RATE_HZ;
        build();
        rebuilt = true;
        return true;
    }

    /** Rebuilds now (a phase change). */
    public void build() {
        sb.setLength(0);
        lines = 0;
        if (in.init) {
            buildInit();
        } else {
            buildPlay();
        }
    }

    private void newLine() {
        if (sb.length() > 0) {
            sb.append('\n');
        }
        lines++;
    }

    private void buildPlay() {
        // 1
        newLine();
        sb.append(in.mode.name()).append("  ").append(in.alliance.name()).append("  ");
        time(in.timeLeftS);
        // 2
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
        // 3
        newLine();
        if (in.shotReady) {
            sb.append("SHOT READY");
        } else {
            sb.append("Shot: ").append(in.fireReason == null ? "waiting" : in.fireReason);
        }
        // 4
        newLine();
        sb.append("Position ").append(in.positionKnown ? "KNOWN" : "UNKNOWN");
        if (in.fixAgeS < 1e6) {
            sb.append(", fix ");
            GyroGuard.appendFixed(sb, in.fixAgeS, 1);
            sb.append(" s ago");
        } else {
            sb.append(", no fix yet");
        }
        // 5
        newLine();
        if (in.pickText != null) {
            sb.append("PICK: ").append(in.pickText);
        } else {
            sb.append("LT: ").append(in.ltText == null ? "nothing near" : in.ltText);
        }
        // 6
        newLine();
        if (present(in.alert)) {
            sb.append(in.alert);
        } else if (present(in.endgame)) {
            sb.append(in.endgame);
        } else {
            sb.append("OK");
        }
    }

    private void buildInit() {
        newLine();
        sb.append("INIT  ").append(in.mode.name()).append("  ").append(in.alliance.name());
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
                sb.append(" (hold RS 1 s on the ZERO stop)");
            }
        }
        newLine();
        sb.append("Surface: ").append(in.surface == null ? "--" : in.surface);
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

    /** The text was rebuilt on the last {@link #update}. */
    public boolean rebuilt() {
        return rebuilt;
    }

    /** Lines in the text. */
    public int lines() {
        return lines;
    }

    /** A new OpMode: rebuild on the next update. */
    public void reset() {
        nextS = Double.NEGATIVE_INFINITY;
        sb.setLength(0);
        lines = 0;
    }
}
