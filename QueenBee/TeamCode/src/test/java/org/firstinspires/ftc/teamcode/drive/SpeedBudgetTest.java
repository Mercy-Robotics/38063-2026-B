package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** ARCHITECTURE.md 12 (D1): the lowest named limit wins, slewed, and its name is Drive/LimitReason. */
public class SpeedBudgetTest {
    private static final double EPS = 1e-9;

    @Test
    public void theLowestNamedLimitWins() {
        SpeedBudget b = new SpeedBudget();
        b.begin();
        b.ask(SpeedBudget.Limit.LIFT_BAND, 0.6);
        b.ask(SpeedBudget.Limit.SLOW_HOLD, 0.4);
        b.ask(SpeedBudget.Limit.ASSIST, 0.8);
        assertEquals(0.4, b.update(0.02, 2.0), EPS);   // the first loop takes the target at once
        assertEquals(SpeedBudget.Limit.SLOW_HOLD, b.reason());
    }

    @Test
    public void nothingAskedIsFullSpeed() {
        SpeedBudget b = new SpeedBudget();
        b.begin();
        b.ask(SpeedBudget.Limit.WALL_NEAR, Double.NaN);
        assertEquals(1.0, b.update(0.02, 2.0), EPS);
        assertEquals(SpeedBudget.Limit.NONE, b.reason());
    }

    @Test
    public void limitsSlewUpAndDown() {
        SpeedBudget b = new SpeedBudget();
        b.begin();
        b.update(0.02, 2.0);
        b.begin();
        b.ask(SpeedBudget.Limit.SLOW_HOLD, 0.4);
        assertEquals(1.0 - 0.04, b.update(0.02, 2.0), EPS);
        assertEquals(SpeedBudget.Limit.SLOW_HOLD, b.reason());
        for (int i = 0; i < 100; i++) {
            b.begin();
            b.ask(SpeedBudget.Limit.SLOW_HOLD, 0.4);
            b.update(0.02, 2.0);
        }
        assertEquals(0.4, b.value(), EPS);
        // released: slews back up, the reason stays until full speed
        b.begin();
        assertEquals(0.44, b.update(0.02, 2.0), EPS);
        assertEquals(SpeedBudget.Limit.SLOW_HOLD, b.reason());
        for (int i = 0; i < 100; i++) {
            b.begin();
            b.update(0.02, 2.0);
        }
        assertEquals(1.0, b.value(), EPS);
        assertEquals(SpeedBudget.Limit.NONE, b.reason());
    }

    @Test
    public void scalesAreClampedAndResetClears() {
        SpeedBudget b = new SpeedBudget();
        b.begin();
        b.ask(SpeedBudget.Limit.FORCED_PARK, -3.0);
        assertEquals(0.0, b.update(0.02, 0.0), EPS);
        b.reset();
        assertEquals(1.0, b.value(), EPS);
        assertEquals(SpeedBudget.Limit.NONE, b.reason());
    }
}
