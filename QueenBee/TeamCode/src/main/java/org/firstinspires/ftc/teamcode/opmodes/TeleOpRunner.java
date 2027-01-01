package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotFactory;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.autonomy.AutonomousTeleOp;
import org.firstinspires.ftc.teamcode.core.MonotonicClock;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.kinetic.KineticPortLive;
import org.firstinspires.ftc.teamcode.kinetic.KineticSetup;
import org.firstinspires.ftc.teamcode.logging.AScopeView;
import org.firstinspires.ftc.teamcode.logging.PoseSource;
import org.firstinspires.ftc.teamcode.nav.PathResult;
import org.firstinspires.ftc.teamcode.shot.ShotPractice;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;
import org.firstinspires.ftc.teamcode.telemetry.DsScreen;

/** Runs {@code QbTeleOp}, {@code QbManualTeleOp}, and {@code QbShotPractice}: its log views, controls page, and {@link DsScreen}. */
final class TeleOpRunner extends RobotRunner {
    private static final ShotSurfaceRebuild.Carry SHOT_CARRY = new ShotSurfaceRebuild.Carry();
    private static final ShotPractice PRACTICE = new ShotPractice();
    private final Bindings.OpMode bindings;
    private TeleOpProgram program;
    private DsScreen screen;

    TeleOpRunner(Bindings.OpMode bindings, String name) {
        super(MatchInputs.Kind.TELEOP, name, SHOT_CARRY);
        this.bindings = bindings;
    }

    @Override
    Robot build(RobotHooks base) {
        return RobotFactory.teleop(parts, MonotonicClock.INSTANCE, new KineticPortLive(false), bindings, base);
    }

    @Override
    void init(OpMode op) {
        super.init(op);
        if (log != null) {
            log.setPoseSource(poseOf(robot.state()));
            log.setPredictedArc(robot.shotStep().solver().arc);
            if (robot.hooks().requests instanceof AutonomousTeleOp) {
                log.view().setPath(pathOf(((AutonomousTeleOp) robot.hooks().requests).nav().path()));
            }
        }
        program = robot.teleop();
        if (program.practice() != null) {
            program.practice().resume(PRACTICE);
        }
        screen = new DsScreen(robot.tuningShadow());
        screen.setGyro(robot.localization().gyroGuard());
        KineticSetup.controls(name, program.labels());
        show();
    }

    void loop() {
        robot.update();
        screen.setAlert(topAlert());
        screen.setSurface(robot.shotStep().surfaceState().name());
        KineticSetup.controls(name, program.labels());
        if (screen.update(program, robot.inputs(), robot.state(), robot.loopContext())) {
            show();
        }
    }

    @Override
    boolean startAllowed() {
        return program.startAllowed(parts.health());
    }

    private void show() {
        beginScreen();
        op.telemetry.addLine(screen.text().toString());
        if (phase() == MatchInputs.Phase.INIT) {
            healthLines();
        }
        op.telemetry.update();
    }

    @Override
    public Alliance alliance() {
        return program != null ? program.intent().alliance() : Alliance.RED;
    }

    // logging cannot import RobotState or nav, so these adapt them

    private static PoseSource poseOf(RobotState s) {
        return new PoseSource() {
            @Override
            public boolean poseValid() {
                return s.poseValid;
            }

            @Override
            public double poseXM() {
                return s.xM;
            }

            @Override
            public double poseYM() {
                return s.yM;
            }

            @Override
            public double poseHeadingRad() {
                return s.headingRad;
            }
        };
    }

    private static AScopeView.PathSource pathOf(PathResult p) {
        return new AScopeView.PathSource() {
            @Override
            public boolean pathValid() {
                return p.valid;
            }

            @Override
            public long pathSeq() {
                return p.seq;
            }

            @Override
            public int pathSegments() {
                return p.segmentCount;
            }

            @Override
            public double pathX(int i) {
                return p.pointX[i];
            }

            @Override
            public double pathY(int i) {
                return p.pointY[i];
            }
        };
    }
}
