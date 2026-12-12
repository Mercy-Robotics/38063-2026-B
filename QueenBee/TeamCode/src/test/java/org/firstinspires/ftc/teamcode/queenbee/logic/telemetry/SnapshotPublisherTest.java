package org.firstinspires.ftc.teamcode.queenbee.logic.telemetry;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.Test;

/** The Kinetic topics: pose, held counts with roles and elements, launch count, mechanisms, home states, and nothing when inactive. */
public class SnapshotPublisherTest {
    private static final class Recorder implements TelemetrySink {
        boolean on = true;
        final List<String> lines = new ArrayList<>();

        @Override
        public boolean active() {
            return on;
        }

        @Override
        public void loop() {
            lines.add("loop");
        }

        @Override
        public void status(String level, String text) {
            lines.add("status " + level + " " + text);
        }

        @Override
        public void put(String topic, double value) {
            lines.add(topic + "=" + value);
        }

        @Override
        public void put(String topic, boolean value) {
            lines.add(topic + "=" + value);
        }

        @Override
        public void put(String topic, String value) {
            lines.add(topic + "=" + value);
        }

        @Override
        public void putRole(String topic, String role, String metaKey, String metaValue, double value) {
            lines.add(topic + " role " + role + " " + metaKey + "=" + metaValue + " " + value);
        }

        @Override
        public void putRole(String topic, String role, boolean value) {
            lines.add(topic + " role " + role + " " + value);
        }

        @Override
        public void pose(String name, double xIn, double yIn, double headingRad, double vxIn, double vyIn, double omega,
                         int tags) {
            lines.add("pose " + name + " " + xIn + " " + yIn);
        }

        @Override
        public void mechanism(String name, double setpoint, double measured, boolean atTarget) {
            lines.add("mech " + name + " " + setpoint + " " + measured + " " + atTarget);
        }

        @Override
        public void mark(String label) {
            lines.add("mark " + label);
        }
    }

    @Test
    public void publishesPoseCountsAndMechanisms() {
        Recorder r = new Recorder();
        SnapshotPublisher p = new SnapshotPublisher(r);
        RobotSnapshot s = new RobotSnapshot();
        s.xIn = 12;
        s.yIn = 34;
        s.pollen = 3;
        s.nectar = 1;
        s.held = 4;
        s.shots = 0;
        s.shooterTargetRpm = 2000;
        s.shooterRpm = 1990;
        s.shooterAtSpeed = true;
        p.publish(s);
        assertTrue(r.lines.contains("pose Robot 12.0 34.0"));
        assertTrue(r.lines.contains("Indexer/HeldPollen role heldCount element=pollen 3.0"));
        assertTrue(r.lines.contains("Indexer/HeldNectar role heldCount element=nectar 1.0"));
        assertTrue(r.lines.contains("Shooter/Shots role launchCount null=null 0.0"));
        assertTrue(r.lines.contains("mech Shooter 2000.0 1990.0 true"));
        assertTrue(r.lines.contains("status ok "));
        // Kinetic.loop() is the OpMode's first line, not the publisher's.
        assertTrue(!r.lines.contains("loop"));

        r.lines.clear();
        s.shots = 1;
        p.publish(s);
        assertTrue(r.lines.contains("mark Shot 1"));
        // Status only when it changes.
        for (String l : r.lines) {
            assertTrue(!l.startsWith("status"));
        }
    }

    @Test
    public void homeStatesArePublishedAndNoSwitchTopic() {
        Recorder r = new Recorder();
        RobotSnapshot s = new RobotSnapshot();
        s.turretHomeState = Topics.homeState(true, false, false);
        s.liftHomeState = Topics.homeState(false, false, true);
        new SnapshotPublisher(r).publish(s);
        assertTrue(r.lines.contains("Turret/HomeState=FAULT"));
        assertTrue(r.lines.contains("Lift/HomeState=DONE"));
        for (String l : r.lines) {
            assertTrue(l, !l.startsWith("Sensors/S4"));
        }
        assertEquals("HOMING", Topics.homeState(false, true, true));
        assertEquals("IDLE", Topics.homeState(false, false, false));
    }

    @Test
    public void unknownBallsArePublished() {
        Recorder r = new Recorder();
        RobotSnapshot s = new RobotSnapshot();
        s.held = 4;
        s.pollen = 4;
        s.unknown = 4;
        new SnapshotPublisher(r).publish(s);
        assertTrue(r.lines.contains("Indexer/HeldPollen role heldCount element=pollen 4.0"));
        assertTrue(r.lines.contains("Indexer/HeldUnknown=4.0"));
    }

    @Test
    public void inactiveSinkGetsNothing() {
        Recorder r = new Recorder();
        r.on = false;
        new SnapshotPublisher(r).publish(new RobotSnapshot());
        assertEquals(0, r.lines.size());
    }
}
