package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

/**
 * Current draw of every hub and motor (Tupu, 19-dec: the robot's main fuse blew twice). Each loop reads ONE device
 * (a current read is its own hub command, ~2-3 ms, not in the bulk read), so a full sweep of the ~10 devices takes ~10
 * loops (~0.2 s) and the loop stays fast. Telemetry shows each device's last and peak amps; the CSV
 * ({@code <opMode>Current}) has every read, to find which motor spikes and when.
 */
public final class FicCurrentMonitor {
    private final List<String> names = new ArrayList<>();
    private final List<HardwareDevice> devices = new ArrayList<>();
    private final double[] now, peak;
    private final RunLog log;
    private final ElapsedTime clock = new ElapsedTime();
    private int next;
    private String peakName = "-";
    private double peakAll = 0, peakAt = 0;

    public FicCurrentMonitor(HardwareMap hw, String opMode) {
        for (LynxModule m : hw.getAll(LynxModule.class)) add(hw, m, "hub ");
        for (DcMotorEx m : hw.getAll(DcMotorEx.class)) add(hw, m, "");
        now = new double[devices.size()];
        peak = new double[devices.size()];
        log = RunLog.open(opMode + "Current", "device", "amps");
    }

    private void add(HardwareMap hw, HardwareDevice d, String prefix) {
        Set<String> n = hw.getNamesOf(d);
        names.add(prefix + (n.isEmpty() ? d.getDeviceName() : n.iterator().next()));
        devices.add(d);
    }

    /** Reads the next device. Call once per loop. */
    public void update() {
        if (devices.isEmpty()) return;
        int i = next;
        next = (next + 1) % devices.size();
        double a;
        try {
            HardwareDevice d = devices.get(i);
            a = d instanceof LynxModule ? ((LynxModule) d).getCurrent(CurrentUnit.AMPS)
                    : ((DcMotorEx) d).getCurrent(CurrentUnit.AMPS);
        } catch (RuntimeException e) {
            return;                                   // a device that cannot report current (e.g. the twin)
        }
        now[i] = a;
        if (a > peak[i]) peak[i] = a;
        if (!names.get(i).startsWith("hub ") && a > peakAll) {
            peakAll = a;
            peakName = names.get(i);
            peakAt = clock.seconds();
        }
        log.row(names.get(i), String.format(java.util.Locale.US, "%.2f", a));
    }

    /** One line per device: amps now (peak), hubs first; then the single highest motor reading and when. */
    public void addTelemetry(Telemetry t) {
        t.addData("max motor A", "%.1f %s at %.0f s", peakAll, peakName, peakAt);
        for (int i = 0; i < devices.size(); i++)
            t.addData("A " + names.get(i), "%.1f (peak %.1f)", now[i], peak[i]);
    }

    public void close() {
        log.close();
    }
}
