package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * FLOWER shovel v2 command (M1-PLAN.md 3.3): one position per loop, sent on change. {@code commanded} false (the safe
 * default) sends nothing, so nothing moves. Only the shovel owner sets these fields ({@code ShovelOwnerTest}): in M1 nobody
 * does; from M5 only {@code subsystems/Shovel}, driven by {@code ShovelMachine}, whose FLOWER-target and empty-robot
 * checks then cannot be bypassed. FLOWER only, never a floor scoop.
 */
public final class ShovelOutputs {
    /** Send {@link #positionCmd} this loop (false = nothing sent). */
    public boolean commanded;
    /** Shovel position (servo units); the hardware maps it to a second corner-pivot servo if the spec has one [WAIT SHOVEL-SPEC-v2]. */
    public double positionCmd;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putBool(commanded);
        r.putDouble(positionCmd);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        commanded = r.getBool();
        positionCmd = r.getDouble();
    }

    /** The safe default: nothing moves, nothing is sent that could move anything. */
    public void safe() {
        commanded = false;
    }
}
