package org.firstinspires.ftc.teamcode.telemetry;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.firstinspires.ftc.teamcode.superstructure.LiftMachine;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.superstructure.TurretZero;
import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.firstinspires.ftc.teamcode.teleop.TeleOpRig;
import org.firstinspires.ftc.teamcode.teleop.TestView;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.junit.Test;

public class DsScreenTest {
    @Test
    public void theLoopLineShowsTheAverageAndTheWorstOfTheLastWindow() {
        DsScreen d = new DsScreen(null);
        d.in().init = false;
        d.update(0.0);
        assertTrue(d.text().toString().endsWith("Loop --"));
        d.loop(0.5);
        for (int i = 0; i < 125; i++) {
            d.loop(0.020);
        }
        d.update(1.0);
        assertTrue(d.text().toString(), d.text().toString().endsWith("Loop 24 ms, worst 500"));
    }

    private static String[] lines(DsScreen d) {
        return d.text().toString().split("\n", -1);
    }

    @Test
    public void playIsSixLines() {
        DsScreen d = new DsScreen(null);
        DsScreen.In in = d.in();
        in.init = false;
        in.mode = TeleOpMode.AIM_ASSIST;
        in.timeLeftS = 65.2;
        in.sup = new SuperState();
        in.sup.countKnown = true;
        in.sup.heldCount = 0;
        in.fireReason = "WHEEL_NOT_AT_SPEED";
        in.positionKnown = true;
        in.fixAgeS = 0.5;
        in.ltText = "FLOWER wall";
        d.update(0.0);
        String[] l = lines(d);
        assertEquals(DsScreen.PLAY_LINES, l.length);
        assertEquals(DsScreen.PLAY_LINES, lines(d).length);
        assertEquals("AIM_ASSIST  RED  1:06", l[0]);
        assertTrue(l[1], l[1].startsWith("Balls ") && l[1].endsWith("0/4"));
        assertEquals("Shot: WHEEL_NOT_AT_SPEED", l[2]);
        assertEquals("Position KNOWN, fix 0.5 s ago", l[3]);
        assertEquals("LT: FLOWER wall", l[4]);
        assertEquals("OK", l[5]);
        in.pickText = "park Pmid";
        in.shotReady = true;
        in.endgame = "ENDGAME: auto park at 0:05.0";
        d.update(1.0);
        l = lines(d);
        assertEquals("SHOT READY", l[2]);
        assertEquals("PICK: park Pmid", l[4]);
        assertEquals("ENDGAME: auto park at 0:05.0", l[5]);
        in.alert = "Heading SUSPECT: drive by hand";
        d.update(2.0);
        assertEquals("the alert comes first", "Heading SUSPECT: drive by hand", lines(d)[5]);
    }

    @Test
    public void rebuildsAtFiveHertz() {
        DsScreen d = new DsScreen(null);
        d.in().init = false;
        assertTrue(d.update(0.0));
        assertFalse(d.update(0.1));
        assertTrue(d.update(0.2));
    }

    @Test
    public void initShowsGyroTurretZeroSurfaceAndDisabledSwitches() {
        DsScreen d = new DsScreen(null);
        DsScreen.In in = d.in();
        in.init = true;
        in.sup = new SuperState();
        in.surface = "OK";
        in.countEntry = 3;
        in.addDisabled("DISABLE_SHOVEL");
        in.addDisabled("DISABLE_FORCED_PARK");
        d.update(0.0);
        String text = d.text().toString();
        assertTrue(text, text.contains("Gyro: --"));
        assertTrue(text, text.contains("Turret zero: UNCONFIRMED (hold RS 1 s on the LEFT stop)"));
        assertTrue(text, text.contains("Surface: OK"));
        assertTrue(text, text.contains("Balls: 3"));
        assertTrue(text, text.contains("OFF: DISABLE_SHOVEL, DISABLE_FORCED_PARK"));
        assertTrue(lines(d).length <= 12);
    }

    @Test
    public void theProgramFillsTheScreenAndNamesTheDisableSwitches() {
        TestView v = new TestView().setBoolean("Pit.DISABLE_FORCED_PARK", true);
        TeleOpRig r = new TeleOpRig(Bindings.OpMode.QB_TELEOP, v);
        DsScreen d = new DsScreen(v);
        r.step();
        d.update(r.prog, r.in, r.s, r.ctx);
        assertTrue(d.text().toString(), d.text().toString().contains("OFF: DISABLE_FORCED_PARK"));
        r.play().run(0.24);
        d.update(r.prog, r.in, r.s, r.ctx);
        assertEquals(DsScreen.PLAY_LINES, lines(d).length);
        assertTrue(lines(d)[0], lines(d)[0].endsWith("2:00"));
    }

    @Test
    public void initSaysWhetherTheForcedParkIsOn() {
        String[] want = {"Forced park ON", "Forced park OFF"};
        Bindings.OpMode[] modes = {Bindings.OpMode.QB_TELEOP, Bindings.OpMode.QB_MANUAL_TELEOP};
        for (int i = 0; i < modes.length; i++) {
            TestView v = new TestView();
            TeleOpRig r = new TeleOpRig(modes[i], v);
            DsScreen d = new DsScreen(v);
            r.step();
            d.update(r.prog, r.in, r.s, r.ctx);
            assertTrue(d.text().toString(), d.text().toString().contains(want[i]));
        }
    }

    private static String show(DsScreen d, TeleOpRig r) {
        r.run(0.3);
        d.update(r.prog, r.in, r.s, r.ctx);
        return d.text().toString();
    }

    private static void has(String text, String part) {
        assertTrue(text, text.contains(part));
    }

    @Test
    public void initNamesAMissingAllianceAndAKeptTurretZero() {
        TeleOpRig r = new TeleOpRig();
        DsScreen d = new DsScreen(r.view);
        Superstructure sup = new Superstructure(new CountingKineticPort());
        d.setSuperstructure(sup);
        has(show(d, r), "NO ALLIANCE PICKED");
        assertFalse(d.text().toString().contains("AUTO's kept"));
        d.setAllianceFromAuto(true);
        TurretZero.Carry c = new TurretZero.Carry();
        c.valid = true;
        sup.zero.acceptHandoff(c, 0, 0);
        sup.zero.confirmAtStop(0);
        String text = show(d, r);
        has(text, "AUTO's kept. If on LEFT stop: STOP, INIT");
        assertFalse(text, text.contains("NO ALLIANCE PICKED"));
    }

    @Test
    public void theLiftLineDoesNotHideAnAlertOrThePark() {
        TeleOpRig r = new TeleOpRig();
        DsScreen d = new DsScreen(r.view);
        Superstructure sup = new Superstructure(new CountingKineticPort());
        LiftMachine.In lift = new LiftMachine.In();
        lift.started = true;
        SuperState state = new SuperState();
        for (int i = 0; i < 100; i++) {
            lift.tS = i * 0.02;
            sup.lift.update(lift, state);
        }
        assertTrue(sup.lift.noCounts());
        d.setSuperstructure(sup);
        r.play();
        has(show(d, r), "LIFT zero refused");
        d.setAlert("SOME_FAULT");
        has(show(d, r), "SOME_FAULT");
        d.setAlert(null);
        r.runTo(70.0);
        has(show(d, r), "ENDGAME");
    }

    @Test
    public void noAllocationAfterWarmUp() {
        AllocMeter meter = AllocMeter.create();
        assumeTrue(meter != null);
        DsScreen d = new DsScreen(null);
        DsScreen.In in = d.in();
        in.init = false;
        in.sup = new SuperState();
        in.fixAgeS = 1.25;
        in.timeLeftS = 90.0;
        final double[] t = {0.0};
        Runnable work = () -> {
            for (int i = 0; i < 200; i++) {
                t[0] += 0.2;
                in.timeLeftS -= 0.2;
                d.update(t[0]);
            }
        };
        for (int i = 0; i < 50; i++) {
            work.run();
        }
        assertEquals(0L, meter.steadyState(work, 20, new long[20]));
    }
}
