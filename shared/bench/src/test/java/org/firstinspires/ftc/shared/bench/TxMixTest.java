package org.firstinspires.ftc.shared.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * FL-02's mixes (TEST-PLAN.md 8.4, M2-PLAN.md 3.2): the ops per loop, the paced rule of ARCHITECTURE.md 5.5 (no two
 * paced reads in one loop; every due battery and IMU read happens within 2 loops), against a stateful reference copy of
 * the schedule, and no allocation. {@code TxMixSyncTest} (QueenBee) checks the slots against {@code QbTuning.Io} and
 * {@code I2cSchedule}.
 */
public class TxMixTest {
    private final MixOp[] ops = new MixOp[TxMix.MAX_OPS];

    @Test
    public void emptyHasNoOps() {
        for (long loop = 0; loop < 100; loop++) {
            assertEquals(0, TxMix.EMPTY.ops(loop, ops));
        }
    }

    @Test
    public void quietAndBusyHaveTheirReadsAndWrites() {
        for (long loop = 0; loop < 300; loop++) {
            int q = TxMix.QUIET.ops(loop, ops);
            assertSame(MixOp.BULK_CH, ops[0]);
            assertSame(MixOp.BULK_EH, ops[1]);
            assertSame(MixOp.I2C_PINPOINT, ops[2]);
            assertEquals(6, count(ops, q, MixOp.WRITE_MOTOR_CH) + count(ops, q, MixOp.WRITE_MOTOR_EH)
                    + count(ops, q, MixOp.WRITE_SERVO) + count(ops, q, MixOp.WRITE_CR_SERVO));
            assertEquals(0, count(ops, q, MixOp.I2C_COLOR_V3));
            int paced = pacedOps(ops, q);
            int b = TxMix.BUSY.ops(loop, ops);
            assertEquals(1, count(ops, b, MixOp.I2C_COLOR_V3));
            assertEquals(10, count(ops, b, MixOp.WRITE_MOTOR_CH) + count(ops, b, MixOp.WRITE_MOTOR_EH)
                    + count(ops, b, MixOp.WRITE_SERVO) + count(ops, b, MixOp.WRITE_CR_SERVO));
            assertEquals("BUSY paces like QUIET", paced, pacedOps(ops, b));
            assertEquals(q + 1 + 4, b);
        }
    }

    @Test
    public void pacedSlotsMatchAStatefulReference() {
        boolean batteryDue = false;
        boolean imuDue = false;
        long lastBatteryDue = -1;
        long lastImuDue = -1;
        for (long loop = 0; loop < 20_000; loop++) {
            if (loop % TxMix.BATTERY_MOD == TxMix.BATTERY_SLOT) {
                batteryDue = true;
                lastBatteryDue = loop;
            }
            if (loop % TxMix.IMU_MOD == TxMix.IMU_SLOT) {
                imuDue = true;
                lastImuDue = loop;
            }
            boolean front = loop % TxMix.FRONT_MOD == 0;
            boolean imu = false;
            boolean battery = false;
            if (!front) {
                if (imuDue) {
                    imu = true;
                    imuDue = false;
                    assertTrue("IMU waited too long at " + loop, loop - lastImuDue <= 2);
                } else if (batteryDue) {
                    battery = true;
                    batteryDue = false;
                    assertTrue("battery waited too long at " + loop, loop - lastBatteryDue <= 2);
                }
            }
            int n = TxMix.QUIET.ops(loop, ops);
            assertEquals("front at " + loop, front, count(ops, n, MixOp.I2C_REV2M_STATUS) == 1);
            assertEquals("imu at " + loop, imu ? TxMix.IMU_READS : 0, count(ops, n, MixOp.I2C_IMU));
            assertEquals("battery at " + loop, battery, count(ops, n, MixOp.BATTERY_READ) == 1);
            assertTrue("two paced reads at " + loop, (front ? 1 : 0) + (imu ? 1 : 0) + (battery ? 1 : 0) <= 1);
        }
    }

    @Test
    public void namesAndSideThreads() {
        assertSame(TxMix.QUIET, TxMix.byName("quiet"));
        assertSame(TxMix.BUSY, TxMix.byName("BUSY"));
        assertSame(TxMix.EMPTY, TxMix.byName("Empty"));
        assertTrue(TxMix.BUSY.sideThreads());
        assertFalse(TxMix.QUIET.sideThreads());
        assertEquals(3, TxMix.all().length);
    }

    @Test
    public void everyOpHasACostKey() {
        for (MixOp op : MixOp.values()) {
            assertTrue(op + " cost key", op.costKey != null && !op.costKey.isEmpty());
        }
    }

    @Test
    public void opsAllocateNothing() {
        ThreadAlloc meter = ThreadAlloc.create();
        if (meter == null) {
            return;
        }
        long best = Long.MAX_VALUE;
        for (int w = 0; w < 6 && best > 0; w++) {
            long a = meter.threadAllocatedBytes();
            long sink = 0;
            for (long loop = 0; loop < 10_000; loop++) {
                sink += TxMix.BUSY.ops(loop, ops) + TxMix.QUIET.ops(loop, ops);
            }
            long b = meter.threadAllocatedBytes();
            ThreadAlloc.last = sink;
            best = Math.min(best, Math.max(0, b - a - meter.overhead()));
        }
        assertEquals("TxMix.ops allocates", 0, best);
    }

    private static int count(MixOp[] ops, int n, MixOp op) {
        int c = 0;
        for (int i = 0; i < n; i++) {
            if (ops[i] == op) {
                c++;
            }
        }
        return c;
    }

    private static int pacedOps(MixOp[] ops, int n) {
        return count(ops, n, MixOp.I2C_REV2M_STATUS) + count(ops, n, MixOp.I2C_IMU) + count(ops, n, MixOp.BATTERY_READ);
    }
}
