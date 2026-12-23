package org.firstinspires.ftc.teamcode.telemetry;

import com.kinetic.FieldDraw;
import com.kinetic.Kinetic;
import com.kinetic.KineticDrive;
import com.kinetic.KineticMechanism;
import com.kinetic.KineticMechanismView;
import com.kinetic.KineticOdometry;
import com.kinetic.KineticRangeSensor;
import com.kinetic.KineticRoles;
import com.kinetic.KineticTopic;
import com.kinetic.KineticVision;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.Topics;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.LimelightInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WallSensorInputs;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;
import org.firstinspires.ftc.teamcode.localization.QbLocalizer;
import org.firstinspires.ftc.teamcode.localization.RejectReason;
import org.firstinspires.ftc.teamcode.localization.TagUpdate;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.firstinspires.ftc.teamcode.superstructure.Mechanisms;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * The robot on Kinetic's pages: field pose, drive, cameras, wall sensors, mechanism drawings, game counts, and alerts.
 * Practice only: {@code Robot} never calls it in competition mode (R704). It reads the robot and changes nothing. The
 * pose, drive, cameras, and one-loop events go out every loop, the rest in four rotating slices. The five controllers
 * publish themselves (Kinetic.mechanismControl), and the Pedro adapter publishes the path.
 */
public final class Dashboard {
    private static final double IN_PER_M = 1.0 / 0.0254;
    private static final int SLICES = 4;
    private static final double FIELD_PERIOD_S = 0.2;
    private static final String[] FACES = {"WallFront", "WallLeft", "WallRight", "WallRear"};
    /** The front sensor's drawn range; the analog lasers use their full scale. */
    private static final double FRONT_MAX_IN = 78.7;
    /** Drawing sizes only (in). */
    private static final double HOOD_IN = 6.0;
    private static final double BED_IN = 6.0;

    private final Robot robot;
    private final RobotState s;
    private final Inputs in;
    private final Mechanisms mech;

    private final KineticOdometry odometry = Kinetic.odometry("Robot").inMeters().radians().frame(Topics.FRAME_PEDRO);
    private final KineticDrive drive = Kinetic.drive("Drive").inMeters().radians();
    private final KineticVision limelight = Kinetic.vision("Limelight").inMeters().frame(Topics.FRAME_PEDRO);
    private final KineticVision webcam = Kinetic.vision("Front");
    private final KineticRangeSensor[] walls = new KineticRangeSensor[WallSensorInputs.FACES];
    private final KineticMechanism hood = Kinetic.mechanism("Hood").units("deg").describe("servo", "deg",
            Math.toDegrees(QbConfig.Hood.STOP_LOW_RAD), Math.toDegrees(QbConfig.Hood.STOP_HIGH_RAD)).tolerance(1.0);
    private final KineticMechanism shovel = Kinetic.mechanism("Shovel").units("deg").describe("servo", "deg", 0.0, 180.0)
            .tolerance(1.0);

    private final KineticMechanismView side = Kinetic.mechanismView("Side", 36.0, 32.0);
    private final KineticMechanismView.Ligament sideLift = side.root("Turret", 18.0 + QbConfig.Turret.AXIS_X_M * IN_PER_M,
            QbConfig.Lift.DECK_Z_LOW_M * IN_PER_M).ligament("Lift", 1.0, 90.0).minLength(0.5);
    private final KineticMechanismView.Ligament sideHood = sideLift.ligament("Hood", HOOD_IN, 0.0);
    private final KineticMechanismView.Wheel sideWheel = sideLift.wheel("Flywheel",
            QbConfig.Shooter.FLYWHEEL_DIAMETER_M * 0.5 * IN_PER_M);
    private final KineticMechanismView.Ligament sideShovel = side.root("ShovelPivot",
            18.0 + QbConfig.Shovel.TIP_X_M * IN_PER_M - BED_IN, 1.0).ligament("Shovel", BED_IN, 180.0);
    private final KineticMechanismView top = Kinetic.mechanismView("Top", 18.0, 18.0);
    private final KineticMechanismView.Ligament topTurret = top.root("Axis", 9.0, 9.0).ligament("Aim", 7.0, 90.0);

    private final KineticTopic hasPiece = topic("Indexer/HasPiece", KineticRoles.GAME_PIECE);
    private final KineticTopic heldPollen = element(topic("Indexer/HeldPollen", KineticRoles.HELD_COUNT), "pollen");
    private final KineticTopic heldNectar = element(topic("Indexer/HeldNectar", KineticRoles.HELD_COUNT), "nectar");
    private final KineticTopic shotsPollen = element(topic("Shooter/ShotsPollen", KineticRoles.LAUNCH_COUNT), "pollen");
    private final KineticTopic shotsNectar = element(topic("Shooter/ShotsNectar", KineticRoles.LAUNCH_COUNT), "nectar");
    private final KineticTopic tipsRed = tips("Score/TipsRed", "red");
    private final KineticTopic tipsBlue = tips("Score/TipsBlue", "blue");

    private int pollenShots;
    private int nectarShots;
    private long alertEvents;
    private Alliance alliance;
    private MatchInputs.Phase phase;
    private double lastFieldS = Double.NEGATIVE_INFINITY;

    public Dashboard(Robot robot) {
        this.robot = robot;
        s = robot.state();
        in = robot.inputs();
        mech = robot.superStep() instanceof Superstructure ? ((Superstructure) robot.superStep()).mech : null;
        double analogIn = QbConfig.WallSensors.ANALOG_FULL_SCALE_M * IN_PER_M;
        wall(WallSensorInputs.FRONT, QbConfig.WallSensors.FRONT_LENS_X_M, QbConfig.WallSensors.FRONT_LENS_Y_M, 0.0,
                FRONT_MAX_IN);
        wall(WallSensorInputs.LEFT, QbConfig.WallSensors.LEFT_LENS_X_M, QbConfig.WallSensors.LEFT_LENS_Y_M, 90.0,
                analogIn);
        wall(WallSensorInputs.RIGHT, QbConfig.WallSensors.RIGHT_LENS_X_M, QbConfig.WallSensors.RIGHT_LENS_Y_M, -90.0,
                analogIn);
        wall(WallSensorInputs.REAR, QbConfig.WallSensors.REAR_LENS_X_M, QbConfig.WallSensors.REAR_LENS_Y_M, 180.0,
                analogIn);
    }

    private void wall(int face, double xM, double yM, double facingDeg, double maxIn) {
        walls[face] = new KineticRangeSensor(FACES[face]).mount(xM * IN_PER_M, yM * IN_PER_M, facingDeg)
                .maxRangeIn(maxIn).frame(Topics.FRAME_PEDRO);
    }

    private static KineticTopic topic(String name, String role) {
        return Kinetic.topic(name).role(role);
    }

    private static KineticTopic element(KineticTopic t, String element) {
        return t.meta(KineticRoles.META_ELEMENT, element);
    }

    private static KineticTopic tips(String name, String alliance) {
        return topic(name, KineticRoles.SCORE_COUNT).meta(KineticRoles.META_ACHIEVEMENT, "hiveTip")
                .meta("alliance", alliance);
    }

    /** Step 15, practice only. */
    public void publish() {
        drive();
        limelight();
        webcam();
        events();
        switch ((int) (robot.loopContext().loopIndex % SLICES)) {
            case 0:
                walls();
                break;
            case 1:
                mechanisms();
                break;
            case 2:
                counts();
                break;
            default:
                Kinetic.inputs("Super", s.sup);
                Kinetic.inputs("Pose", s.loc);
                break;
        }
        double t = robot.loopContext().tS;
        if (t - lastFieldS >= FIELD_PERIOD_S) {
            lastFieldS = t;
            field();
        }
    }

    private void drive() {
        if (s.poseValid) {
            odometry.pose(s.xM, s.yM, s.headingRad).velocity(s.vxMPerS, s.vyMPerS, s.omegaRadPerS)
                    .tagsInView(in.limelight.valid ? in.limelight.tagCount : 0).send();
            double c = Math.cos(s.headingRad);
            double n = Math.sin(s.headingRad);
            drive.chassis(c * s.vxMPerS + n * s.vyMPerS, c * s.vyMPerS - n * s.vxMPerS, s.omegaRadPerS);
        }
        DriveOutputs o = robot.outputs().drive;
        double fl = o.power(DriveOutputs.FL);
        double fr = o.power(DriveOutputs.FR);
        double bl = o.power(DriveOutputs.BL);
        double br = o.power(DriveOutputs.BR);
        drive.wheels(fl, fr, bl, br).command((fl + fr + bl + br) / 4.0, (fr + bl - fl - br) / 4.0,
                (fr + br - fl - bl) / 4.0).send();
        if (in.hub.batteryFresh) {
            Kinetic.battery(in.hub.batteryV);
        }
    }

    private void limelight() {
        LimelightInputs l = in.limelight;
        limelight.status(l.connected ? "OK" : "DISCONNECTED").pipeline(l.pipeline).latencyMs(l.captureLatencyMs)
                .captureAgeMs(l.captureLatencyMs + l.targetingLatencyMs + l.stalenessMs);
        if (!l.connected || !l.valid || l.tagCount == 0) {
            limelight.noTarget().send();
            return;
        }
        limelight.valid(true).target(l.txDeg[0], l.tyDeg[0], l.taPct[0]).tags(l.tagId, l.tagCount);
        TagUpdate.Out fix = robot.localization().localizer().tagOut();
        if (fix.sent) {
            limelight.robotPose(fix.xM, fix.yM, fix.hRad, fix.tagCount).stdDevs(fix.sxM, fix.syM, fix.sHRad);
        }
        limelight.send();
    }

    private void webcam() {
        WebcamInputs w = in.webcam;
        webcam.status(w.connected ? "OK" : "DISCONNECTED").latencyMs(w.procNs * 1e-6)
                .imageSize(CameraModel.WIDTH_PX, CameraModel.HEIGHT_PX);
        if (!w.connected || w.count == 0) {
            webcam.noTarget().send();
            return;
        }
        webcam.valid(true);
        for (int i = 0; i < w.count; i++) {
            webcam.box(w.detX[i], w.detY[i], w.detW[i], w.detH[i], 0.0);
        }
        webcam.send();
    }

    private void walls() {
        QbLocalizer q = robot.localization().localizer();
        for (int f = 0; f < WallSensorInputs.FACES; f++) {
            KineticRangeSensor w = walls[f];
            if (s.poseValid) {
                w.robotPose(s.xM * IN_PER_M, s.yM * IN_PER_M, s.headingRad);
            }
            double rangeM = q.wallSensors().latestM(f);
            RejectReason why = q.wallUpdate().reason(f);
            if (!in.walls.connected[f]) {
                w.reject("DISCONNECTED");
            } else if (why != RejectReason.NONE) {
                w.reject(why.name());
            } else if (Double.isNaN(rangeM)) {
                w.reject("NO_READING");
            } else {
                w.reading(rangeM * IN_PER_M);
            }
            w.send();
        }
    }

    private void mechanisms() {
        if (mech == null) {
            return;
        }
        double hoodGoal = Math.toDegrees(mech.shooter.hoodCommandRad());
        double hoodDeg = s.sup.hoodFeedbackValid ? Math.toDegrees(s.sup.hoodRad) : Double.NaN;
        servo(hood, hoodGoal, hoodDeg);
        Shovel bed = mech.shovel;
        double bedGoal = bed.drive() == Shovel.Drive.HOLD_POSITION ? bed.alphaFor(bed.commandServoDeg()) : Double.NaN;
        servo(shovel, bedGoal, bed.alphaDeg());

        sideLift.length(mech.lift.positionM() * IN_PER_M).targetLength(mech.lift.goalM() * IN_PER_M);
        sideHood.angle((Double.isNaN(hoodDeg) ? hoodGoal : hoodDeg) - 90.0).targetAngle(hoodGoal - 90.0);
        sideWheel.speed(mech.shooter.wheelRadPerS()).targetSpeed(mech.shooter.targetRadPerS());
        sideShovel.angle(bed.alphaDeg()).targetAngle(bedGoal);
        side.send();
        topTurret.angle(mech.turret.angleDeg() + 90.0).targetAngle(mech.turret.goalDeg() + 90.0);
        top.send();
    }

    private static void servo(KineticMechanism m, double goalDeg, double measuredDeg) {
        if (!Double.isNaN(goalDeg)) {
            m.setpoint(goalDeg);
        }
        if (!Double.isNaN(measuredDeg)) {
            m.measured(measuredDeg);
        }
        m.send();
    }

    private void counts() {
        SuperState sup = s.sup;
        int nectar = 0;
        for (int i = 0; i < sup.queue.size(); i++) {
            if (sup.queue.type(i).isNectar()) {
                nectar++;
            }
        }
        hasPiece.put(sup.heldCount > 0);
        heldPollen.put(Math.max(0, sup.heldCount - nectar)); // a ball of unknown type counts as POLLEN
        heldNectar.put(nectar);
        shotsPollen.put(pollenShots);
        shotsNectar.put(nectarShots);
        tipsRed.put(robot.localization().hives().tips(TagMap.HIVE_RED));
        tipsBlue.put(robot.localization().hives().tips(TagMap.HIVE_BLUE));
        Alerts.Level level = robot.alerts().highestActive();
        Kinetic.status(level == null ? "ok" : kineticLevel(level), level == null ? sup.goal.name() : topAlert(level));
    }

    private String topAlert(Alerts.Level level) {
        Alerts a = robot.alerts();
        for (int id = 0; id < a.size(); id++) {
            if (a.isActive(id) && a.level(id) == level) {
                return a.name(id);
            }
        }
        return "";
    }

    private static String kineticLevel(Alerts.Level level) {
        return level == Alerts.Level.ERROR ? "error" : level == Alerts.Level.WARNING ? "warn" : "info";
    }

    /** One-loop events: shots, alerts, the alliance, and the match phase. */
    private void events() {
        if (s.sup.ballFired) {
            if (s.sup.firedPiece == BallType.OWN_NECTAR || s.sup.firedPiece == BallType.OPPONENT_NECTAR) {
                nectarShots++;
            } else {
                pollenShots++;
            }
            Kinetic.mark("Shot");
        }
        if (in.match.alliance != alliance) {
            alliance = in.match.alliance;
            Kinetic.setAlliance(alliance == Alliance.BLUE ? "blue" : "red");
        }
        if (in.match.phase != phase) {
            phase = in.match.phase;
            Kinetic.mark(phase.name());
        }
        Alerts a = robot.alerts();
        long fresh = Math.min(a.eventTotal() - alertEvents, a.eventCount());
        alertEvents = a.eventTotal();
        for (int i = a.eventCount() - (int) fresh; i < a.eventCount(); i++) {
            int id = a.eventId(i);
            if (!a.eventRaised(i)) {
                Kinetic.info("Alerts", a.name(id) + " cleared");
            } else if (a.level(id) == Alerts.Level.ERROR) {
                Kinetic.notify("error", a.name(id), a.detail(id));
            } else {
                Kinetic.log(kineticLevel(a.level(id)), "Alerts", a.name(id));
            }
        }
    }

    /** The world model's balls and robots, and the solved shot. */
    private void field() {
        FieldDraw d = Kinetic.field("World", Topics.FRAME_PEDRO);
        WorldView w = robot.hooks().world.view();
        for (int i = 0; i < w.ballCount(); i++) {
            d.circle(w.ballXM(i) * IN_PER_M, w.ballYM(i) * IN_PER_M, 1.5, w.ballSource(i) == WorldView.SOURCE_SEEN
                    ? "#f2c200" : "#8a7a30");
        }
        for (int i = 0; i < w.robotCount(); i++) {
            d.circle(w.robotXM(i) * IN_PER_M, w.robotYM(i) * IN_PER_M, w.robotRadiusM(i) * IN_PER_M, "#d9534f");
        }
        ShotSolution shot = s.shot;
        if (shot.feasible) {
            d.line(new double[]{shot.releaseX * IN_PER_M, shot.releaseY * IN_PER_M, shot.crossX * IN_PER_M,
                    shot.crossY * IN_PER_M}, s.fire.permit ? "#3fbf5f" : "#9aa0a6", 1.5, !s.fire.permit);
        }
        d.send();
    }
}
