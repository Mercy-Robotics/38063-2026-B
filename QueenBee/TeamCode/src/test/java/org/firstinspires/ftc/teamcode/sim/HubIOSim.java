package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.HubIO;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.OutputCache;

/**
 * Both hubs in the sim (ARCHITECTURE.md 5.3 to 5.5, 7.2): {@link #beginLoop} clears the MANUAL bulk caches and plans
 * this loop's paced I2C reads with the robot's {@code I2cSchedule}; {@link #updateInputs} makes the two bulk reads
 * (the EH one only while the link is usable), the EH link watch with the robot's {@code LinkWatch} (the 2 Hz probe in
 * its slot while quarantined), and the battery read in its slot. The battery is {@code V = Voc - I R} (G21).
 */
public final class HubIOSim implements HubIO {
    private final SimBus bus;
    private final int[] ehMotors;

    HubIOSim(SimBus bus) {
        this.bus = bus;
        ehMotors = new int[]{bus.chFlywheel, bus.chLift, bus.chIntake, bus.chIndexer};
    }

    @Override
    public void beginLoop(long loopIndex, double tS) {
        bus.chCleared = true;
        bus.ehCleared = true;
        bus.cache.beginLoop(loopIndex);
        bus.slow.beginLoop();
        bus.schedule.plan(loopIndex, bus.frontArmed, bus.docking, bus.imuBurst, bus.imuFast, bus.link.probeWanted(tS));
    }

    @Override
    public void updateInputs(HubInputs in) {
        SimBus.ChSnapshot ch = bus.ch();
        in.chBulkOk = true;
        in.sampleNs = ch.sampleNs;
        in.chResetSuspect = false;
        in.ehProbeThisLoop = false;
        double tS = bus.world.nowS();
        if (bus.link.ehLost()) {
            bus.ehCleared = false;               // no EH read while quarantined
            in.ehBulkOk = false;
            if (bus.schedule.ehProbe) {
                long before = bus.timing.cursorNs();
                boolean ok;
                HubLinkPlant link = bus.world.hubLink;
                if (link.ehFresh() || link.eh == HubLinkPlant.Mode.FROZEN) {
                    bus.read(TxKind.EH_PROBE, bus.devEhHub);
                    ok = link.ehFresh();
                } else {
                    bus.tx.add(TxKind.EH_PROBE, bus.devEhHub);
                    link.downCalls++;
                    if (link.eh == HubLinkPlant.Mode.TIMEOUT) {
                        bus.timing.chargeTimeout(link.ehTimeoutMs);
                    } else {
                        bus.timing.charge(TxKind.EH_PROBE);
                    }
                    ok = false;
                }
                long probeNs = bus.timing.cursorNs() - before;
                bus.link.probeResult(tS, ok, probeNs);
                in.ehProbeThisLoop = true;
                in.ehProbeNs = probeNs;
                if (ok) {
                    bus.ehCleared = true;        // back: the next EH read takes a fresh bulk
                }
            }
        } else {
            SimBus.EhSnapshot eh = bus.eh();
            in.ehBulkOk = eh.ok;
            in.ehSampleNs = eh.sampleNs;
            boolean failed = bus.ehFailedThisLoop || !eh.ok;
            bus.ehFailedThisLoop = false;
            bus.link.update(tS, failed, eh.fingerprint(), ehCommanded());
        }
        in.ehLink = bus.link.state();
        if (bus.schedule.battery) {
            bus.read(TxKind.I2C_READ, bus.devBattery);
            in.batteryV = bus.world.battery.volts;
            in.batteryFresh = true;
        } else {
            in.batteryFresh = false;
        }
    }

    private boolean ehCommanded() {
        for (int m : ehMotors) {
            double v = bus.cache.lastSent(m);
            if (!Double.isNaN(v) && Math.abs(v) > OutputCache.MOTOR_THRESHOLD) {
                return true;
            }
        }
        return false;
    }
}
