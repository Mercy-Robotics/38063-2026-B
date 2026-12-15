package org.firstinspires.ftc.teamcode.math;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The shot's plain mutable vector (M4-PLAN.md 3.2): every operation in place, chained, allocation-free. */
public class Vec3Test {
    private static final double EPS = 1e-15;

    private static void near(Vec3 v, double x, double y, double z) {
        assertEquals(x, v.x, EPS);
        assertEquals(y, v.y, EPS);
        assertEquals(z, v.z, EPS);
    }

    @Test
    public void arithmetic() {
        Vec3 a = new Vec3(1, 2, 3);
        Vec3 b = new Vec3(-4, 5, 0.5);
        Vec3 o = new Vec3();
        assertSame(o, o.add(a, b));
        near(o, -3, 7, 3.5);
        near(o.sub(a, b), 5, -3, 2.5);
        near(o.scale(a, -2), -2, -4, -6);
        near(o.set(a).addScaled(b, 2), -7, 12, 4);
        assertEquals(1 * -4 + 2 * 5 + 3 * 0.5, Vec3.dot(a, b), EPS);
        assertEquals(Vec3.dot(a, b), a.dot(b), 0.0);
        near(o.zero(), 0, 0, 0);
    }

    @Test
    public void crossFollowsTheRightHandRule() {
        Vec3 x = new Vec3(1, 0, 0);
        Vec3 y = new Vec3(0, 1, 0);
        Vec3 o = new Vec3();
        near(o.cross(x, y), 0, 0, 1);
        near(o.cross(y, x), 0, 0, -1);
        // backspin for travel along +x: axis -y, and (-y) x (+x) points up
        near(o.cross(new Vec3(0, -1, 0), x), 0, 0, 1);
        Vec3 a = new Vec3(1, 2, 3);
        Vec3 b = new Vec3(-4, 5, 0.5);
        o.cross(a, b);
        assertEquals(0.0, o.dot(a), 1e-12);
        assertEquals(0.0, o.dot(b), 1e-12);
    }

    @Test
    public void normsAndNormalize() {
        Vec3 v = new Vec3(3, 4, 12);
        assertEquals(13.0, v.norm(), EPS);
        assertEquals(169.0, v.normSq(), EPS);
        assertEquals(5.0, v.normXy(), EPS);
        assertEquals(13.0, v.normalize(), EPS);
        assertEquals(1.0, v.norm(), 1e-15);
        Vec3 z = new Vec3();
        assertEquals(0.0, z.normalize(), 0.0);
        near(z, 0, 0, 0);
        assertEquals(13.0, new Vec3(3, 4, 12).distanceTo(new Vec3()), EPS);
    }

    @Test
    public void rotateZTurnsCounterClockwiseAndKeepsZ() {
        double a = 0.7;
        Vec3 v = new Vec3(1, 0, 2).rotateZ(StrictMath.cos(a), StrictMath.sin(a));
        near(v, StrictMath.cos(a), StrictMath.sin(a), 2);
        v.set(0, 1, 0).rotateZ(0, 1);
        near(v, -1, 0, 0);
    }

    @Test
    public void finiteness() {
        assertTrue(new Vec3(1, 2, 3).isFinite());
        assertFalse(new Vec3(Double.NaN, 0, 0).isFinite());
        assertFalse(new Vec3(0, Double.POSITIVE_INFINITY, 0).isFinite());
    }
}
