// STUDENTS change this file: the gamepad buttons (Xbox names; Menu = START, View = BACK).
package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * SUPERSEDED by PORT-MAP.md 6 (mode changes are 1 s holds, not toggles; intake and indexer jobs are gamepad 1 only since
 * 2026-12-12): do not wire it; M5 {@code Bindings} replaces it (M0 review, rules m5).
 * <p>
 * Queen Bee TeleOp buttons, from proposal/controls.json (proposal 1, 2026-12-09). Every control the team 38063 TeleOp uses keeps
 * its place and its kind of job; new jobs go only on controls the team leaves free (D-pad left and right after PLAY, the stick
 * presses). The sticks are hard-wired: left stick = drive (field-centric), right stick x = turn.
 * <p>
 * Modes: POLLEN (D-pad left, default at PLAY), NECTAR (D-pad right), FLOWER (left stick press; again = POLLEN),
 * MANUAL (right stick press; again = the last mode).
 */
@PortedFrom(value = "skeleton:config/Controls.java", retireIn = "M5")
public final class Controls {
    private Controls() {
    }

    // ---- same place and job as the team TeleOp ----
    /** HOLD: intake; stops at 4 (G407). Either gamepad. */
    public static Button INTAKE_BUTTON = Button.RIGHT_BUMPER;
    /** HOLD: fire volley at the up CELL (POLLEN, NECTAR); FLOWER mode: POLLEN to the HIVE; MANUAL: shoot by hand, turret forward. */
    public static Button FIRE_BUTTON = Button.RIGHT_TRIGGER;
    /** HOLD: element assist; the mode picks it (POLLEN: corner, NECTAR: LOADING ZONE, FLOWER: extract, MANUAL: tool by hand). */
    public static Button ASSIST_BUTTON = Button.LEFT_TRIGGER;
    /** HOLD: slow drive (Driving.SLOW_MODE_SCALE). */
    public static Button SLOW_MODE_BUTTON = Button.LEFT_BUMPER;
    /** HOLD: indexer backward (jam); beats shooting. Either gamepad. */
    public static Button UNJAM_INDEXER_BUTTON = Button.Y;
    /** HOLD: flywheel backward (jam); beats shooting. Either gamepad. */
    public static Button UNJAM_SHOOTER_BUTTON = Button.B;
    /** HOLD: roller backward (ball out). Either gamepad. */
    public static Button REVERSE_INTAKE_BUTTON = Button.A;
    /** HOLD: intake backward slowly with the visor open (vectoring wheels share the intake motor). Either gamepad. */
    public static Button GENTLE_REVERSE_BUTTON = Button.X;
    /** HOLD 0.5 s: set the field heading (front facing away from you). */
    public static Button HEADING_RESET_BUTTON = Button.BACK;
    /** Press: field-centric / robot-centric. */
    public static Button DRIVE_MODE_BUTTON = Button.START;
    /** HOLD: shoot by hand, no aiming (turret locked forward). MANUAL: press = one range step farther. */
    public static Button HAND_SHOOT_BUTTON = Button.DPAD_UP;
    /** HOLD: park in the LOADING ZONE. MANUAL: press = one range step nearer. */
    public static Button PARK_BUTTON = Button.DPAD_DOWN;

    // ---- new jobs on free controls ----
    /** Press: POLLEN mode. MANUAL: normal shot (reset); hold {@link #TURRET_REHOME_HOLD_SEC}: re-home the turret. */
    public static Button POLLEN_MODE_BUTTON = Button.DPAD_LEFT;
    /** Press: NECTAR mode. MANUAL: lift up / down (hold 1 s: re-home the lift). */
    public static Button NECTAR_MODE_BUTTON = Button.DPAD_RIGHT;
    /** Press: FLOWER mode (again: POLLEN). */
    public static Button FLOWER_MODE_BUTTON = Button.LEFT_STICK_BUTTON;
    /** Press: MANUAL on (again: back to the last mode). */
    public static Button MANUAL_MODE_BUTTON = Button.RIGHT_STICK_BUTTON;
    /**
     * GAMEPAD 2, press: toggle the driver override of the "recent Limelight fix" fire rule (a PROPOSAL: it does nothing unless
     * QbTuning.Vision.TELEOP_OVERRIDE_ALLOWED is set after the user's OK).
     */
    public static Button VISION_OVERRIDE_BUTTON = Button.BACK;

    // ---- INIT (gamepad 1), as in the team TeleOp ----
    public static Button ALLIANCE_RED_BUTTON = Button.DPAD_LEFT;
    public static Button ALLIANCE_BLUE_BUTTON = Button.DPAD_RIGHT;
    /** INIT: auto picker previous and next route. */
    public static Button MENU_PREVIOUS_ROUTE_BUTTON = Button.DPAD_UP;
    public static Button MENU_NEXT_ROUTE_BUTTON = Button.DPAD_DOWN;
    /**
     * TeleOp INIT only, when no AUTO handed over the count: the driver counts the balls in the robot by eye (starts at 4,
     * sensors.md F36). The count stays "suspect" until a clean volley or the purge check.
     */
    public static Button COUNT_UP_BUTTON = Button.DPAD_UP;
    public static Button COUNT_DOWN_BUTTON = Button.DPAD_DOWN;

    // ---- open decision (controls.json): purge check = Y and B held together for 1 s, turret on target only ----
    public static double PURGE_HOLD_SEC = 1.0;
    /** MANUAL: hold D-pad right this long to re-home the lift (once per hold). */
    public static double LIFT_REHOME_HOLD_SEC = 1.0;
    /** MANUAL: hold D-pad left this long to re-home the turret against its hard stop (once per hold). */
    public static double TURRET_REHOME_HOLD_SEC = 1.0;

    // ---- feedback ----
    public static int RUMBLE_BLIP_MS = 80;
    public static int RUMBLE_LONG_MS = 500;
    /** Gamepad light per alliance (red, green, blue, 0 to 1). */
    public static double[] RED_LED = {1.0, 0.0, 0.0};
    public static double[] BLUE_LED = {0.0, 0.0, 1.0};

    /** FIXED (safety): jam-clearing powers may never be set above this (0 to 1). */
    public static final double UNJAM_MAX_POWER = 0.5;
}
