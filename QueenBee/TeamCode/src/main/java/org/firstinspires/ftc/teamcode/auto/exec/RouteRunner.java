package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.auto.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.auto.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.auto.routes.Step;
import org.firstinspires.ftc.teamcode.config.QbTuning.Count;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * Runs an {@link AutoRoute} step by step through {@link AutoActions} (the team route library's RouteExecutor, cut down for the
 * Queen Bee skeleton). Each step ends on its own condition or its time limit; a step that cannot run safely is skipped with a
 * note. Pure Java: call {@link #update} once per loop.
 */
@PortedFrom(value = "skeleton:logic/auto/RouteRunner.java", retireIn = "M6")
public final class RouteRunner {
    private static final int MAX_BALLS = 4;

    private final AutoRoute route;
    private final AutoActions robot;
    private int index;
    private double stepStartSec = Double.NaN;
    private int startCount;
    private boolean flowerStarted;
    private boolean tipSignaled;
    private String note = "";
    private boolean done;

    public RouteRunner(AutoRoute route, AutoActions robot) {
        this.route = route;
        this.robot = robot;
    }

    public void update(double nowSec) {
        if (done) {
            return;
        }
        if (index >= route.size()) {
            finish();
            return;
        }
        Step s = route.step(index);
        boolean entry = Double.isNaN(stepStartSec);
        if (entry) {
            stepStartSec = nowSec;
            startCount = robot.held();
            flowerStarted = false;
            tipSignaled = false;
        }
        double t = nowSec - stepStartSec;
        switch (s.kind()) {
            case START:
                next(nowSec);
                break;
            case PARK:
                if (entry) {
                    robot.setLift(false);  // the lift lowers before PARK (controls.json)
                }
                robot.driveTo(s.pose(), s.maxPower());
                if (robot.driveArrived() || t > 5.0) {
                    robot.stopDrive();
                    next(nowSec);
                }
                break;
            case DRIVE:
                robot.driveTo(s.pose(), s.maxPower());
                if (robot.driveArrived() || t > 5.0) {
                    robot.stopDrive();
                    next(nowSec);
                }
                break;
            case INTAKE: {
                int left = Math.max(0, s.count());
                if (entry && s.source() == IntakeSource.GARDEN && !robot.gardenStartAllowed(left)) {
                    note = "GARDEN skipped: it would make more than 4 (G407)";
                    next(nowSec);
                    break;
                }
                robot.setIntake(s.source(), true);
                robot.driveTo(s.pose(), s.maxPower());
                boolean got = robot.held() - startCount >= s.count() || robot.limitCount() >= MAX_BALLS;
                if (got || t > s.seconds()) {
                    robot.setIntake(s.source(), false);
                    robot.stopDrive();
                    next(nowSec);
                }
                break;
            }
            case FLOWER: {
                if (!flowerStarted) {
                    robot.driveTo(s.pose(), s.maxPower());
                    if (robot.driveArrived() || t > 3.0) {
                        robot.stopDrive();
                        flowerStarted = true;
                    }
                    break;
                }
                robot.setFlowerRun(t <= s.seconds(), s.pose());
                if ((t > 0.5 && robot.flowerStowed()) || t > s.seconds() + 2.0) {
                    robot.setFlowerRun(false, s.pose());
                    next(nowSec);
                }
                break;
            }
            case SHOOT:
                robot.setFire(true);
                if (!tipSignaled && s.tipShots() > 0 && startCount - robot.held() >= s.tipShots()) {
                    tipSignaled = true;
                    robot.onTipByShotCount();
                }
                if ((robot.held() == 0 && !robot.firing()) || t > s.seconds()) {
                    robot.setFire(false);
                    next(nowSec);
                }
                break;
            case LIFT:
                robot.setLift(s.up());
                if ((t > 0.1 && robot.liftAtTarget()) || t > s.seconds()) {
                    next(nowSec);
                }
                break;
            case WAIT:
                if (t >= s.seconds()) {
                    next(nowSec);
                }
                break;
            case WAIT_FOR_TIP:
                if (robot.tipSeen() || t >= s.seconds()) {
                    next(nowSec);
                }
                break;
            default:
                next(nowSec);
        }
    }

    private void next(double nowSec) {
        index++;
        stepStartSec = Double.NaN;
        if (index >= route.size()) {
            finish();
        }
    }

    private void finish() {
        done = true;
        robot.stopDrive();
        robot.setFire(false);
        robot.setFlowerRun(false, null);
    }

    /** Stop everything (end of AUTO). */
    public void stop() {
        if (!done) {
            robot.setIntake(IntakeSource.FLOOR, false);
            finish();
        }
    }

    public boolean done() {
        return done;
    }

    /** Index of the running step, or -1 when done (Kinetic routeStep). */
    public int stepIndex() {
        return done ? -1 : index;
    }

    public String note() {
        return note;
    }

    public AutoRoute route() {
        return route;
    }
}
