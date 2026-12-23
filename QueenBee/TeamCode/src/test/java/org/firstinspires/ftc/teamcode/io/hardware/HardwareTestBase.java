package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;

/** The shared parts of one hardware IO test: clock, counters, write cache, slow queue, and loop state. */
abstract class HardwareTestBase {
    final Fakes.FakeClock clock = new Fakes.FakeClock();
    final TxCounter tx = new TxCounter();
    final Faults faults = new Faults();
    final OutputCache cache = new OutputCache(tx, 8);
    final HardwareLoop loop = new HardwareLoop(clock);
    /** Takes the slow writes (null drops them). */
    SlowTarget target;
    final SlowWriteQueue slow = new SlowWriteQueue(tx, (kind, device, arg, value) -> {
        if (target != null) {
            target.slowWrite(kind, arg, value);
        }
    });
    private long cacheLoop = 1;

    void nextLoop() {
        tx.beginLoop();
        cache.beginLoop(cacheLoop++);
    }

    void runSlowWrite() {
        slow.beginLoop();
        slow.runOne();
    }
}
