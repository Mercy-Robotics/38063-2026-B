package org.firstinspires.ftc.teamcode.queenbee.logic.telemetry;

/**
 * Where the robot publishes its dashboard data. {@code kinetic.KineticBridge} sends it to Kinetic when the Kinetic library is in
 * the project (and does nothing in competition mode); {@link #NONE} drops it. Implementations must never throw into robot code.
 */
public interface TelemetrySink {
    /** False when nothing listens (no library, or Kinetic competition mode). */
    boolean active();

    /** Once per loop pass (loop-time topics). */
    void loop();

    /** Robot status, sent only when it changes. Level: ok, info, warn, error. */
    void status(String level, String text);

    void put(String topic, double value);

    void put(String topic, boolean value);

    void put(String topic, String value);

    /** A number with a role and one meta pair (for example heldCount with element = pollen). Meta may be null. */
    void putRole(String topic, String role, String metaKey, String metaValue, double value);

    /** A boolean with a role. */
    void putRole(String topic, String role, boolean value);

    /** Robot pose (in, rad), velocity (in/s, rad/s), and AprilTags that corrected it (0 = odometry only). */
    void pose(String name, double xIn, double yIn, double headingRad, double vxIn, double vyIn, double omega, int tags);

    /** Mechanism readouts: Setpoint, Measured, AtTarget under the name. */
    void mechanism(String name, double setpoint, double measured, boolean atTarget);

    /** A labeled event tick (on events, not every loop). */
    void mark(String label);

    /** A sink that drops everything. */
    TelemetrySink NONE = new TelemetrySink() {
        @Override
        public boolean active() {
            return false;
        }

        @Override
        public void loop() {
        }

        @Override
        public void status(String level, String text) {
        }

        @Override
        public void put(String topic, double value) {
        }

        @Override
        public void put(String topic, boolean value) {
        }

        @Override
        public void put(String topic, String value) {
        }

        @Override
        public void putRole(String topic, String role, String metaKey, String metaValue, double value) {
        }

        @Override
        public void putRole(String topic, String role, boolean value) {
        }

        @Override
        public void pose(String name, double xIn, double yIn, double headingRad, double vxIn, double vyIn, double omega,
                         int tags) {
        }

        @Override
        public void mechanism(String name, double setpoint, double measured, boolean atTarget) {
        }

        @Override
        public void mark(String label) {
        }
    };
}
