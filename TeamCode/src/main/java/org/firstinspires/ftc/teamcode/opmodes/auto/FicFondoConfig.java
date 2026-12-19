package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;

/** Fic Fondo's numbers (FicThreeTipAutoFondo), live in Panels. RED Pedro inches, MATCH seconds. */
@Configurable
public final class FicFondoConfig {
    private FicFondoConfig() {}

    /** START: square on the far wall, intake touching it (front 8.72 in, CAD); x 60 is 1.1 in clear of the far
     *  FLOWER's base (x <= 50.5) and 2.2 in of the centre line (70.6). Legal start (G304) only touching a wall, in
     *  our half, out of the FLOWERs and the LOADING ZONE. */
    public static double START_X = 60.0, START_Y = 132.45, START_H = 90.0;
    /** Seconds from START before it moves (default 6: the partner's AUTO goes first). */
    public static double WAIT_S = 6.0;
    /** Shoot the PRELOAD at all; at the second CELL (false: the first). */
    public static boolean SHOOT = true, CELL_SECOND = true;
    /** Volley pose: 1.5 in off the far wall, ~39.4 in from the second CELL's mouth (57.8, 91.7), as the wall shot's
     *  ~41 in. AIM_AUTO_H: heading worked out so the shooter (rear) faces the chosen CELL's mouth. */
    public static double AIM_X = 60.0, AIM_Y = 131.0, AIM_H = 86.8;
    public static boolean AIM_AUTO_H = true;
    /** Flywheel rpm for the volley: 2160 measured for ~41 in (FAR_WALL_RPM). Another distance needs its own rpm. */
    public static double RPM = 2160.0;
    /** No volley after this MATCH time (s): later, it skips the shot and parks. */
    public static double SHOOT_BY_S = 20.0;
    /** PARK at all. Preset: 0 TOP end, 1 BOTTOM end (FicThreeTipAutoFondo.PARK_PRESETS), 2 custom: PARK_X/Y/H. */
    public static boolean PARK = true;
    public static int PARK_PRESET = 0;
    public static double PARK_X = 10.5, PARK_Y = 118.5, PARK_H = 180.0;
    /** Which AUTO the partner runs: 0 Fic Pared (goes to the far wall at ~13-16.5 s: this robot parks at once, out of its
     *  way), 1 Fic Pared Garden (shoots from SHOOT_SECOND beside our PARK at ~10.7-15.7 s and parks by ~17.7 s: this
     *  robot waits at the far wall until 18 s, then parks), 2 custom: PARK_NOT_BEFORE_S. */
    public static int PARTNER = 1;
    /** Custom (PARTNER 2): it does not start for PARK before this MATCH time (s), waiting where it shot. */
    public static double PARK_NOT_BEFORE_S = 0.0;
    /** A point it goes by on the way to PARK (around a partner's path). */
    public static boolean VIA = false;
    public static double VIA_X = 40.0, VIA_Y = 120.0, VIA_H = 180.0;
}
