package org.firstinspires.ftc.teamcode.core;

/** The time source of {@link LoopTimer} and the {@link ComputeWorker} time limits; never a loop decision input. */
public interface NanoSource {
    long nanos();
}
