package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The hubs' status LEDs as a marker for the test videos: an OpMode turns them {@link #MARK} at the instant it orders
 * the gate open, so a frame of the video can be matched to the same instant in its {@link RunLog}. Only useful when a
 * hub is in the frame.
 */
public final class HubLed {
    /** ARGB colours. */
    public static final int MARK = 0xFF00FF00, IDLE = 0xFF0000FF;

    private HubLed() {}

    public static void set(HardwareMap hardwareMap, int argb) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setConstant(argb);
    }
}
