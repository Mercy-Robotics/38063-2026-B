package org.firstinspires.ftc.teamcode.io.hardware;

import org.firstinspires.ftc.teamcode.core.Clock;
import org.firstinspires.ftc.teamcode.io.I2cSchedule;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/** The per-loop state the hardware IOs share. Not a logged input: each decision it drives shows up in the Inputs. */
final class HardwareLoop {
    final Clock clock;
    final I2cSchedule schedule = new I2cSchedule();
    long loopIndex = -1;
    /** The hardware's loop time (s), set at the start of the loop. */
    double tS;
    /** This loop's bulk-read stamps (ns). */
    long chSampleNs;
    long ehSampleNs;
    /** The hub's bulk data is good this loop: its device getters may run (else each would read the hub). */
    boolean chOk = true;
    boolean ehOk = true;
    /** The pacing requests of the last write phase. */
    boolean frontArmed;
    boolean docking;
    boolean imuBurst;
    boolean imuFast;
    /** This loop's match phase: IOs with blocking calls run them only outside RUNNING. */
    MatchInputs.Phase phase = MatchInputs.Phase.INIT;
    /** A TeleOp OpMode: the hub IO keeps looking for a lost Expansion Hub. */
    boolean teleOp;

    HardwareLoop(Clock clock) {
        this.clock = clock;
    }

    long nowNs() {
        return clock.nowNs();
    }
}
