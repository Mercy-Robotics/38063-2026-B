package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.auto.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;

import java.util.List;

/**
 * Driver Station AUTO picker for INIT (works with Kinetic's competition mode on): D-pad up and down step through the routes,
 * D-pad left and right pick RED or BLUE, as in the team's Auto Route Picker. Pure Java.
 */
@PortedFrom("skeleton:logic/auto/RoutePicker.java")
public final class RoutePicker {
    private final List<AutoRoute> routes;
    private int index;
    private Alliance alliance = Alliance.RED;

    public RoutePicker(List<AutoRoute> routes) {
        this.routes = routes;
    }

    public void update(boolean prev, boolean next, boolean red, boolean blue) {
        if (routes.isEmpty()) {
            return;
        }
        if (next) {
            index = (index + 1) % routes.size();
        }
        if (prev) {
            index = (index - 1 + routes.size()) % routes.size();
        }
        if (red) {
            alliance = Alliance.RED;
        }
        if (blue) {
            alliance = Alliance.BLUE;
        }
    }

    public Alliance alliance() {
        return alliance;
    }

    /** The chosen route for the chosen alliance. */
    public AutoRoute chosen() {
        return routes.get(index).forAlliance(alliance);
    }

    /** Menu line: "Route 2 of 5: GARDEN and shoot, PARK". */
    public String line() {
        return "Route " + (index + 1) + " of " + routes.size() + ": " + routes.get(index).title();
    }

    public int index() {
        return index;
    }
}
