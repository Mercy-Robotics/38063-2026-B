package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotFactory;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.auto.routes.TaskScripts;
import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.kinetic.KineticPortLive;
import org.firstinspires.ftc.teamcode.kinetic.KineticSetup;
import org.firstinspires.ftc.teamcode.math.Pose2;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.telemetry.AutoDisplay;

/**
 * Queen Bee AUTO. In INIT, gamepad 1 X picks BLUE and B picks RED, and D-pad up and down pick the planner (the default)
 * or a script; each pick's start pose seeds the localizer, and X or B again re-seeds it after the robot moved.
 */
@Autonomous(name = "QB Auto", group = "Queen Bee", preselectTeleOp = "QB TeleOp")
public class QbAuto extends OpMode {
    private final Runner run = new Runner();

    @Override
    public void init() {
        if (MatchLock.MATCH_LOCK) {
            Kinetic.competitionMode(true); // R704: before any other Kinetic call
        }
        KineticSetup.once();
        run.init(this);
    }

    @Override
    public void init_loop() {
        run.loop();
        Kinetic.loop();
    }

    @Override
    public void start() {
        run.start();
    }

    @Override
    public void loop() {
        run.loop();
        Kinetic.loop();
    }

    @Override
    public void stop() {
        // Never turns competition mode off: the AUTO-to-TeleOp transition is part of the match (R704).
        run.stop();
    }

    private static final class Runner extends RobotRunner {
        private static final ShotSurfaceRebuild.Carry SHOT_CARRY = new ShotSurfaceRebuild.Carry();
        /** Loops between Driver Station screens (about 5 Hz). */
        private static final int SCREEN_EVERY = 20;

        private AutoRequestSource source;
        private Alliance alliance = Alliance.RED;
        private final AutoDisplay display = new AutoDisplay();
        private int seededChoice = -1;
        private Alliance seededAlliance;
        private boolean lastPressed;
        private int loops;
        private final StringBuilder runText = new StringBuilder(160);

        Runner() {
            super(MatchInputs.Kind.AUTO, "QB Auto", SHOT_CARRY);
        }

        @Override
        Robot build(RobotHooks base) {
            return RobotFactory.auto(parts, MonotonicClock.INSTANCE, new KineticPortLive(false), base);
        }

        @Override
        void init(OpMode op) {
            super.init(op);
            ALLIANCE_CARRY.picked = null; // a new match
            source = (AutoRequestSource) robot.hooks().requests;
            KineticSetup.autoControls(name);
            show();
        }

        void loop() {
            boolean inInit = phase() == MatchInputs.Phase.INIT;
            alliance = ALLIANCE_CARRY.autoLoop(inInit, op.gamepad1.x, op.gamepad1.b, alliance);
            if (inInit) {
                // on a press or a change only: a seed every loop would block the gyro zero
                boolean pressed = op.gamepad1.x || op.gamepad1.b;
                if (seededChoice != source.choice() || seededAlliance != alliance || pressed && !lastPressed) {
                    seed();
                }
                lastPressed = pressed;
            }
            robot.update();
            display.update(source);
            if (++loops % SCREEN_EVERY == 0) {
                show();
            }
        }

        private void seed() {
            seededChoice = source.choice();
            seededAlliance = alliance;
            Pose2 p = alliance.fromRed(TaskScripts.startPoseIn(source.choiceScript()), FieldPoints.SIZE_IN);
            robot.seedPose(FieldFrames.toMeters(p.x), FieldFrames.toMeters(p.y), p.heading);
            display.route(source.choiceScript(), source.choiceTitle(), alliance, p);
        }

        private void show() {
            beginScreen();
            if (phase() == MatchInputs.Phase.INIT) {
                op.telemetry.addLine(AutoDisplay.turretLine(robot.state().sup, true));
                op.telemetry.addLine("Alliance " + alliance + " (X blue, B red)");
                op.telemetry.addLine(source.choiceTitle() + " (D-pad up/down)");
                healthLines();
            } else {
                runText.setLength(0);
                runText.append("t ").append((int) (source.matchTimeS() * 10.0) / 10.0)
                        .append("  ").append(source.executor().current().kind.name())
                        .append(' ').append(source.executor().status().name())
                        .append("\nplans ").append(source.director().plansUsed)
                        .append("  fallbacks ").append(source.director().fallbacksUsed);
                if (robot.state().sup.turretUntagged) {
                    runText.append('\n').append(AutoDisplay.turretLine(robot.state().sup, false));
                }
                if (robot.state().loc.driveHold) {
                    runText.append("\nAUTO HOLD: ").append(robot.state().loc.holdReason.name())
                            .append(" (robot will not drive)");
                }
                if ((robot.state().sup.ledFlags & SuperState.LED_GATE_RETRIES_SPENT) != 0) {
                    runText.append("\nGATE FAULT: 2 automatic retries used");
                }
                String alert = topAlert();
                if (alert != null) {
                    runText.append('\n').append(alert);
                }
                op.telemetry.addLine(runText.toString());
            }
            op.telemetry.update();
        }

        @Override
        public Alliance alliance() {
            return alliance;
        }
    }
}
