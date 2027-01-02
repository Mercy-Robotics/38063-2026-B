package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.GamepadInputs;
import org.firstinspires.ftc.teamcode.io.hardware.HardwareFixture;
import org.firstinspires.ftc.teamcode.io.hardware.HardwareParts;
import org.firstinspires.ftc.teamcode.teleop.TeleOpRig;
import org.junit.After;
import org.junit.Test;

public class TeleOpRunnerTest {
    @After
    public void forget() {
        RobotRunner.ALLIANCE_CARRY.picked = null;
    }

    /** The runner is the match source: what it says is what the intent reads next loop. */
    private static void loop(TeleOpRunner run, TeleOpRig r) {
        r.in.match.alliance = run.alliance();
        r.step();
    }

    private static TeleOpRunner started(TeleOpRig r) {
        TeleOpRunner run = new TeleOpRunner(Bindings.OpMode.QB_TELEOP, "QB TeleOp");
        run.parts = (HardwareParts) new HardwareFixture(run).parts();
        run.adopt(r.prog);
        run.start();
        return run;
    }

    @Test
    public void aRestartedTeleOpKeepsAutosAlliance() {
        RobotRunner.ALLIANCE_CARRY.initLoop(true, false, Alliance.RED);
        assertSame(Alliance.BLUE, started(new TeleOpRig()).alliance());
        assertSame(Alliance.BLUE, started(new TeleOpRig()).alliance());
    }

    @Test
    public void anOldPickIsAnotherMatchs() {
        RobotRunner.ALLIANCE_CARRY.pick(Alliance.BLUE);
        RobotRunner.ALLIANCE_CARRY.pickedNs -= (long) ((RobotRunner.AllianceCarry.MAX_AGE_S + 1.0) * 1e9);
        assertSame(Alliance.RED, started(new TeleOpRig()).alliance());
    }

    /** A field delay: the press is long past, but AUTO kept looping in INIT and then ran. */
    @Test
    public void autoRenewsThePickWhileItWaitsAndRuns() {
        RobotRunner.AllianceCarry carry = new RobotRunner.AllianceCarry();
        long step = (long) (0.7 * RobotRunner.AllianceCarry.MAX_AGE_S * 1e9);
        carry.autoLoop(true, true, false, Alliance.RED);
        for (boolean inInit : new boolean[] {true, false}) {
            carry.pickedNs -= step;
            assertSame(Alliance.BLUE, carry.autoLoop(inInit, false, false, Alliance.BLUE));
            assertSame(Alliance.BLUE, carry.current());
        }
    }

    @Test
    public void aRestartKeepsTheDriversCorrection() {
        // RED corrected to BLUE: with no carried correction the restart would start on RED
        RobotRunner.ALLIANCE_CARRY.pick(Alliance.RED);
        TeleOpRig r = new TeleOpRig();
        TeleOpRunner run = started(r);
        loop(run, r);
        r.hold(0, GamepadInputs.DPAD_RIGHT);
        loop(run, r);
        run.alliance();
        assertSame(Alliance.BLUE, started(new TeleOpRig()).alliance());
    }

    @Test
    public void onlyAPressInAutoInitPicksTheAlliance() {
        RobotRunner.AllianceCarry carry = new RobotRunner.AllianceCarry();
        assertSame(Alliance.RED, carry.initLoop(false, false, Alliance.RED));
        assertNull(carry.picked);
        assertSame(Alliance.BLUE, carry.initLoop(true, false, Alliance.RED));
        assertSame(Alliance.BLUE, carry.initLoop(false, false, Alliance.BLUE));
        assertSame(Alliance.BLUE, carry.picked);
        assertSame(Alliance.RED, carry.initLoop(false, true, Alliance.BLUE));
        assertSame(Alliance.RED, carry.picked);
    }

    @Test
    public void teleOpStartsWithAutosAllianceAndTheDriverCanChangeIt() {
        RobotRunner.ALLIANCE_CARRY.pick(Alliance.BLUE);
        TeleOpRunner run = new TeleOpRunner(Bindings.OpMode.QB_TELEOP, "QB TeleOp");
        TeleOpRig r = new TeleOpRig();
        run.adopt(r.prog);
        loop(run, r);
        assertSame(Alliance.BLUE, r.intent().alliance());
        r.hold(0, GamepadInputs.DPAD_LEFT);
        loop(run, r);
        r.releaseAll().play();
        loop(run, r);
        assertSame(Alliance.RED, r.intent().alliance());
        assertSame(Alliance.RED, run.alliance());
    }
}
