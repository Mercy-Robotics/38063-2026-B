package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * One shot table: rows {range in, hood deg, rpm}, sorted by range. Lookup interpolates linearly between rows and clamps at the
 * ends (with {@link Shot#inRange} false outside the table). Pure Java.
 */
@PortedFrom(value = "skeleton:logic/shooter/ShotTable.java", retireIn = "M4")
public final class ShotTable {
    /** A looked-up shot. */
    public static final class Shot {
        public final double rangeIn;
        public final double hoodDeg;
        public final double rpm;
        /** False when the range is outside the table (clamped to the nearest row). */
        public final boolean inRange;

        public Shot(double rangeIn, double hoodDeg, double rpm, boolean inRange) {
            this.rangeIn = rangeIn;
            this.hoodDeg = hoodDeg;
            this.rpm = rpm;
            this.inRange = inRange;
        }

        /** Encoder ticks per second for the 28-count flywheel encoder. */
        public double ticksPerSec(double ticksPerRev) {
            return rpm * ticksPerRev / 60.0;
        }
    }

    private final double[][] rows;

    /** @param rows {range in, hood deg, rpm}; copied and sorted by range. Needs at least one row. */
    public ShotTable(double[][] rows) {
        if (rows == null || rows.length == 0) {
            throw new IllegalArgumentException("shot table needs at least one row");
        }
        this.rows = new double[rows.length][];
        for (int i = 0; i < rows.length; i++) {
            if (rows[i].length < 3) {
                throw new IllegalArgumentException("row " + i + " needs {range, hood, rpm}");
            }
            this.rows[i] = rows[i].clone();
        }
        java.util.Arrays.sort(this.rows, (a, b) -> Double.compare(a[0], b[0]));
    }

    public Shot lookup(double rangeIn) {
        if (Double.isNaN(rangeIn)) {
            return new Shot(rangeIn, rows[0][1], rows[0][2], false);
        }
        if (rangeIn <= rows[0][0]) {
            return new Shot(rangeIn, rows[0][1], rows[0][2], rangeIn == rows[0][0]);
        }
        int last = rows.length - 1;
        if (rangeIn >= rows[last][0]) {
            return new Shot(rangeIn, rows[last][1], rows[last][2], rangeIn == rows[last][0]);
        }
        for (int i = 0; i < last; i++) {
            double[] a = rows[i];
            double[] b = rows[i + 1];
            if (rangeIn <= b[0]) {
                double t = (b[0] == a[0]) ? 0.0 : (rangeIn - a[0]) / (b[0] - a[0]);
                return new Shot(rangeIn, a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]), true);
            }
        }
        return new Shot(rangeIn, rows[last][1], rows[last][2], false);
    }

    public double minRangeIn() {
        return rows[0][0];
    }

    public double maxRangeIn() {
        return rows[rows.length - 1][0];
    }

    public int size() {
        return rows.length;
    }
}
