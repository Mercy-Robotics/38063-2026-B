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
import org.junit.Test;

import org.firstinspires.ftc.teamcode.io.I2cSchedule;
import org.firstinspires.ftc.teamcode.sim.SimFiles;

/** The FL-02 bench mixes pace their I2C reads exactly as {@code I2cSchedule} does, so the bench histogram measures this loop. */
public class TxMixSyncTest {
    @Test
    public void pacedSlotsMatch() {
        assertEquals("FRONT_MOD", I2cSchedule.FRONT_MOD, TxMix.FRONT_MOD);
        assertEquals("BATTERY_MOD", I2cSchedule.BATTERY_MOD, TxMix.BATTERY_MOD);
        assertEquals("BATTERY_SLOT", I2cSchedule.BATTERY_SLOT, TxMix.BATTERY_SLOT);
        assertEquals("IMU_MOD", I2cSchedule.IMU_MOD, TxMix.IMU_MOD);
        assertEquals("IMU_SLOT", I2cSchedule.IMU_SLOT, TxMix.IMU_SLOT);
    }

    @Test
    public void everyLoopPacesLikeI2cSchedule() {
        I2cSchedule s = new I2cSchedule();
        MixOp[] ops = new MixOp[TxMix.MAX_OPS];
        for (TxMix mix : new TxMix[]{TxMix.QUIET, TxMix.BUSY}) {
            s.reset();
            for (long loop = 0; loop < 15_000; loop++) {
                s.plan(loop, true, false, false, false, false);
                int n = mix.ops(loop, ops);
                String at = mix + " loop " + loop;
                assertEquals(at + " front poll", s.frontPoll ? 1 : 0, count(ops, n, MixOp.I2C_REV2M_STATUS));
                assertEquals(at + " IMU", s.imu ? TxMix.IMU_READS : 0, count(ops, n, MixOp.I2C_IMU));
                assertEquals(at + " battery", s.battery ? 1 : 0, count(ops, n, MixOp.BATTERY_READ));
            }
        }
    }

    @Test
    public void fastHeadingOnlyAddsImuReads() {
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
            slowImu += slow.imu ? 1 : 0;
            fastImu += fast.imu ? 1 : 0;
            fastBattery += fast.battery ? 1 : 0;
            mixBattery += count(ops, n, MixOp.BATTERY_READ);
        }
        assertEquals(15_000 / I2cSchedule.IMU_MOD, slowImu);
        assertEquals(15_000 / I2cSchedule.IMU_FAST_MOD, fastImu);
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
