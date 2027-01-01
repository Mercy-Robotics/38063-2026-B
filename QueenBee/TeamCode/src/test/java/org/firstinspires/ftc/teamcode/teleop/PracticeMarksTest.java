package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotPractice;
import org.firstinspires.ftc.teamcode.sim.shot.ShotRig;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.firstinspires.ftc.teamcode.sim.shot.SolverPolicy;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** QB Shot Practice from the buttons to {@code QbTuning}, on a real solver answer. */
public class PracticeMarksTest {
    private static final double ETA = QbTuning.Shot.ETA0_POLLEN;
    private static final double ETA_N = QbTuning.Shot.ETA0_NECTAR;
    private static final double DEG = QbTuning.Shot.DALPHA_POLLEN_DEG;
    private static final double DEG_N = QbTuning.Shot.DALPHA_NECTAR_DEG;

    private final TeleOpRig r = new TeleOpRig(Bindings.OpMode.QB_SHOT_PRACTICE, new TestView());
    private final ShotParams p = new ShotParams();
    private final ShotRig rig = new ShotRig(new ShotTruthWorld(ShotTruthWorld.Kind.NOISE_OFF, 1L,
            ShotTruthWorld.RobotValues.fromRobot()));
    private final SolverPolicy solver = new SolverPolicy(rig);

    @Before
    public void aim() {
        rig.shoot(solver, new ShotRig.Spot().set(ShotPractice.RANGE_M, 0.0, 0.0, ShotParams.POLLEN),
                new ShotRig.ShotRecord());
        solver.step().solveAndGate(Alliance.RED, FireMode.AIM_ASSIST, 0.0, r.s.shot, r.s.fire);
        assertTrue(r.s.shot.feasible);
        r.play();
        loop();
    }

    @After
    public void restore() {
        QbTuning.Shot.ETA0_POLLEN = ETA;
        QbTuning.Shot.ETA0_NECTAR = ETA_N;
        QbTuning.Shot.DALPHA_POLLEN_DEG = DEG;
        QbTuning.Shot.DALPHA_NECTAR_DEG = DEG_N;
    }

    private void loop() {
        r.step();
        if (r.in.match.phase == MatchInputs.Phase.RUNNING) { // as in Robot
            r.prog.practice().watch(r.s, p, solver.step().solver());
        }
        r.s.sup.ballFired = false;
    }

    private void fired() {
        r.s.sup.ballFired = true;
        r.s.sup.firedPiece = BallType.POLLEN;
        loop();
    }

    private void press(int button) {
        r.hold(1, button);
        loop();
        r.releaseAll();
        loop();
    }

    private String line() {
        StringBuilder sb = new StringBuilder();
        r.prog.practice().line(sb);
        return sb.toString();
    }

    @Test
    public void fireHoldsUntilTheShotIsMarked() {
        r.rt(1.0);
        loop();
        assertFalse(r.s.requests.holdFire);
        assertSame(FireMode.AIM_ASSIST, r.s.requests.fireMode);
        fired();
        loop();
        assertTrue("no mark yet", r.s.requests.holdFire);
        assertTrue(line(), line().startsWith("MARK THE POLLEN"));
        press(GamepadInputs.DPAD_RIGHT);
        assertFalse(r.s.requests.holdFire);
        assertTrue(line(), line().contains("29 left"));
    }

    @Test
    public void aMarkWithoutAShotAndASkipCountNothing() {
        press(GamepadInputs.DPAD_DOWN);
        assertTrue(line(), line().contains("30 left"));
        fired();
        r.in.gamepad.leftTrigger[0] = 1.0;
        loop();
        r.releaseAll();
        loop();
        assertFalse(r.s.requests.holdFire);
        assertTrue(line(), line().contains("30 left"));
        assertEquals(ETA, QbTuning.Shot.ETA0_POLLEN, 0.0);
    }

    @Test
    public void highMarksSlowTheShotAndStoppingEarlyRestoresTheOldValue() {
        for (int i = 0; i < ShotPractice.GROUP; i++) {
            assertEquals("no change before a full group", ETA, QbTuning.Shot.ETA0_POLLEN, 0.0);
            fired();
            press(GamepadInputs.DPAD_LEFT); // hit the top edge and dropped: too fast
        }
        assertTrue("the real ratio is higher", QbTuning.Shot.ETA0_POLLEN > ETA);
        assertEquals("NECTAR was not shot", ETA_N, QbTuning.Shot.ETA0_NECTAR, 0.0);
        r.in.match.phase = MatchInputs.Phase.STOPPED;
        loop();
        assertEquals(ETA, QbTuning.Shot.ETA0_POLLEN, 0.0);
    }

    @Test
    public void thirtyMarksKeepTheNewValueAndAnEditedOneStaysInRange() {
        for (int i = 0; i < ShotPractice.SHOTS_PER_PIECE; i++) {
            fired();
            press(GamepadInputs.DPAD_UP);
        }
        r.in.match.phase = MatchInputs.Phase.STOPPED;
        loop();
        assertTrue(QbTuning.Shot.ETA0_POLLEN > ETA);
        assertTrue(QbTuning.Shot.ETA0_POLLEN <= ETA * (1.0 + ShotPractice.SPAN_REL) + 1e-9);
    }

    @Test
    public void noModeChangeAndNoForcedPark() {
        r.hold(0, GamepadInputs.RIGHT_STICK_BUTTON);
        for (int i = 0; i < 60; i++) {
            loop();
        }
        assertSame(TeleOpMode.AIM_ASSIST, r.intent().mode());
        r.releaseAll();
        for (int i = 0; i < 5800; i++) {
            loop();
        }
        assertSame(ForcedPark.State.OFF, r.intent().forcedPark().state());
    }
}
