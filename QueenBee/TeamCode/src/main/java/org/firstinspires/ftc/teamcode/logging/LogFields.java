package org.firstinspires.ftc.teamcode.logging;

/** An object with a fixed log layout: {@link #read} takes the fields in the order {@link #write} put them. */
public interface LogFields {
    void write(LogRecord r);

    void read(LogRecord r);
}
