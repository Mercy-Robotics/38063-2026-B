package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.shared.bench.MixOp;
import org.firstinspires.ftc.shared.bench.TxMix;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.io.I2cSchedule;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.junit.Test;

/**
 * FL-02's mixes pace their I2C reads exactly as Queen Bee does (M2-PLAN.md 1.1, 3.2; ARCHITECTURE.md 5.5): the
 * {@code TxMix} slots equal {@code QbTuning.Io} (front period, battery period and slot, IMU period and slot), the
 * paced reads of every loop equal {@code I2cSchedule}'s with the front armed (not docking, no burst, no probe), and a
 * paced IMU read is as many transactions as {@code ImuIOHardware} counts. A change on either side fails here, so the
 * hub histogram FL-02 measures stays the loop Queen Bee runs.
 */
public class TxMixSyncTest {
    @Test
    public void pacedSlotsEqualQbTuningIo() {
        assertEquals("FRONT_MOD", QbTuning.Io.FRONT_MOD, TxMix.FRONT_MOD);
        assertEquals("BATTERY_MOD", QbTuning.Io.BATTERY_MOD, TxMix.BATTERY_MOD);
        assertEquals("BATTERY_SLOT", QbTuning.Io.BATTERY_SLOT, TxMix.BATTERY_SLOT);
        assertEquals("IMU_MOD", QbTuning.Io.IMU_MOD, TxMix.IMU_MOD);
        assertEquals("IMU_SLOT", QbTuning.Io.IMU_SLOT, TxMix.IMU_SLOT);
    }

    @Test
    public void everyLoopPacesLikeI2cSchedule() {
        I2cSchedule s = new I2cSchedule();
        s.reset();
        MixOp[] ops = new MixOp[TxMix.MAX_OPS];
        for (TxMix mix : new TxMix[]{TxMix.QUIET, TxMix.BUSY}) {
            s.reset();
            for (long loop = 0; loop < 15_000; loop++) {
                s.plan(loop, true, false, false, false);
                int n = mix.ops(loop, ops);
                String at = mix + " loop " + loop;
                assertEquals(at + " front poll", s.frontPoll ? 1 : 0, count(ops, n, MixOp.I2C_REV2M_STATUS));
                assertEquals(at + " IMU", s.imu ? TxMix.IMU_READS : 0, count(ops, n, MixOp.I2C_IMU));
                assertEquals(at + " battery", s.battery ? 1 : 0, count(ops, n, MixOp.BATTERY_READ));
            }
        }
    }

    /**
     * M3 G2: the fast heading slot (AUTO and IMU heading mode) adds IMU reads only. The front poll still matches every mix
     * loop for loop, the battery is still served once per slot, and no loop holds two paced reads. The FL-02 mixes model
     * the routine slot; a fast-heading mix is a handoff to the bench owner (docs/m3/handoffs-m3-core.md).
     */
    @Test
    public void fastHeadingOnlyAddsImuReads() {
        assertEquals(5, QbTuning.Io.IMU_FAST_MOD);
        assertEquals("the fast slot divides the routine one", 0, QbTuning.Io.IMU_MOD % QbTuning.Io.IMU_FAST_MOD);
        I2cSchedule slow = new I2cSchedule();
        I2cSchedule fast = new I2cSchedule();
        MixOp[] ops = new MixOp[TxMix.MAX_OPS];
        int slowImu = 0;
        int fastImu = 0;
        int fastBattery = 0;
        int mixBattery = 0;
        for (long loop = 0; loop < 15_000; loop++) {
            slow.plan(loop, true, false, false, false, false);
            fast.plan(loop, true, false, false, true, false);
            int n = TxMix.BUSY.ops(loop, ops);
            assertEquals("loop " + loop, count(ops, n, MixOp.I2C_REV2M_STATUS), fast.frontPoll ? 1 : 0);
            assertEquals("loop " + loop, true, fast.pacedThisLoop() <= 1);
            slowImu += slow.imu ? 1 : 0;
            fastImu += fast.imu ? 1 : 0;
            fastBattery += fast.battery ? 1 : 0;
            mixBattery += count(ops, n, MixOp.BATTERY_READ);
        }
        assertEquals(15_000 / QbTuning.Io.IMU_MOD, slowImu);
        assertEquals(15_000 / QbTuning.Io.IMU_FAST_MOD, fastImu);
        assertEquals(mixBattery, fastBattery);
    }

    @Test
    public void imuReadIsAsManyTransactionsAsTheHardwareCounts() throws IOException {
        File imu = new File(SimFiles.projectRoot(),
                "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/io/hardware/ImuIOHardware.java");
        String text = new String(Files.readAllBytes(imu.toPath()), StandardCharsets.UTF_8);
        Matcher m = Pattern.compile("tx\\s*\\.\\s*add\\s*\\(\\s*TxKind\\s*\\.\\s*I2C_READ\\b").matcher(text);
        int adds = 0;
        while (m.find()) {
            adds++;
        }
        assertEquals("ImuIOHardware's I2C_READ count per read", adds, TxMix.IMU_READS);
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
}
