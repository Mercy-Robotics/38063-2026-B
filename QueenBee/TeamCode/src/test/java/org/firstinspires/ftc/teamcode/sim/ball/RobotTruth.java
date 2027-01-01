package org.firstinspires.ftc.teamcode.sim.ball;

/** What the ball world reads from and pushes into the robot's plants (truth only, frame F). */
public interface RobotTruth {
    double xM();

    double yM();

    double headingRad();

    double vxMps();

    double vyMps();

    double omegaRadPerS();

    /** Intake roller surface speed (m/s, + pulls a ball in). */
    double intakeSurfaceMps();

    /** Indexer surface speed (m/s, + moves a ball toward the gate). */
    double indexerSurfaceMps();

    /** The gate crank CR servo's command, -1 to 1. */
    double gatePower();

    /** The gate servo's asked crank angle when it is a positional servo (deg, 0 closed, 180 open); NaN: none asked. */
    default double gateDeg() {
        return Double.NaN;
    }

    /** The escapement pads are on the robot and clamped. */
    default boolean padsClamped() {
        return false;
    }

    /** Flywheel main-shaft speed (rad/s). */
    double flywheelMainRadPerS();

    /** The main shaft right after a ball left (the wheel dip), rad/s. */
    void flywheelAfterLaunch(double mainRadPerS);

    double turretRad();

    double turretRateRadPerS();

    double hoodRad();

    double liftM();

    /** Shovel bail angle (deg: 0 INSERT, 180 STOW) [VERIFY SHOVEL-v2]. */
    double shovelAlphaDeg();

    /** Roller ball loads: share of free speed taken (0 to 1), and whether a wedged ball holds it. */
    void rollerLoads(double intakeLoad, boolean intakeJam, double indexerLoad, boolean indexerJam);

    /** Any actuator powered this step (a motor power not 0, or a servo moving): the referee's G403 and G404 check. */
    boolean anyPowered();

    /** A settable stand-in for tests (no plants). */
    final class Simple implements RobotTruth {
        public double x = 1.0;
        public double y = 1.0;
        public double heading;
        public double vx;
        public double vy;
        public double omega;
        public double intakeMps;
        public double indexerMps;
        public double gate;
        public double wheelMain;
        public double turret;
        public double turretRate;
        public double hood = StrictMath.toRadians(60.0);
        public double lift;
        public double shovelAlpha = 180.0;
        public boolean powered;
        public double intakeLoad;
        public boolean intakeJam;
        public double indexerLoad;
        public boolean indexerJam;
        public int launches;

        @Override public double xM() {
            return x;
        }

        @Override public double yM() {
            return y;
        }

        @Override public double headingRad() {
            return heading;
        }

        @Override public double vxMps() {
            return vx;
        }

        @Override public double vyMps() {
            return vy;
        }

        @Override public double omegaRadPerS() {
            return omega;
        }

        @Override public double intakeSurfaceMps() {
            return intakeMps;
        }

        @Override public double indexerSurfaceMps() {
            return indexerMps;
        }

        @Override public double gatePower() {
            return gate;
        }

        @Override public double flywheelMainRadPerS() {
            return wheelMain;
        }

        @Override public void flywheelAfterLaunch(double mainRadPerS) {
            wheelMain = mainRadPerS;
            launches++;
        }

        @Override public double turretRad() {
            return turret;
        }

        @Override public double turretRateRadPerS() {
            return turretRate;
        }

        @Override public double hoodRad() {
            return hood;
        }

        @Override public double liftM() {
            return lift;
        }

        @Override public double shovelAlphaDeg() {
            return shovelAlpha;
        }

        @Override public void rollerLoads(double intakeLoad, boolean intakeJam, double indexerLoad, boolean indexerJam) {
            this.intakeLoad = intakeLoad;
            this.intakeJam = intakeJam;
            this.indexerLoad = indexerLoad;
            this.indexerJam = indexerJam;
        }

        @Override public boolean anyPowered() {
            return powered;
        }
    }
}
