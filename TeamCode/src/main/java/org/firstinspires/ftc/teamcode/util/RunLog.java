package org.firstinspires.ftc.teamcode.util;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.Writer;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * One CSV file per test run, so every run on the robot can be traced back to the code and the settings that made it.
 *
 * <p>The file starts with {@code # key=value} lines: the build commit of the APK ({@link #buildCommit()}), the OpMode,
 * the wall-clock start time and whatever parameters the OpMode adds with {@link #header}. Then one CSV row per loop,
 * with {@code t_s} (seconds since the log opened, from {@link System#nanoTime()}) and {@code dt_ms} (time since the
 * previous row) added in front of the OpMode's own columns.
 *
 * <p>Rows are kept in memory and written by {@link #flush()} (call it when the robot is idle, e.g. after a burst) and
 * {@link #close()}, so writing the file never stretches a control loop. Past {@link #AUTO_FLUSH_CHARS} it flushes by
 * itself.
 *
 * <p>Directory: the environment variable {@code FIC_LOG_DIR} when it is set, else {@link #DEFAULT_DIR} on the Control
 * Hub. If the file cannot be written the log turns itself off ({@link #error()} says why) and the OpMode runs anyway.
 */
public final class RunLog {
    /** Where the logs go on the Control Hub: pull them with {@code adb pull /sdcard/FIRST/data/fic}. */
    public static final String DEFAULT_DIR = "/sdcard/FIRST/data/fic";
    static final int AUTO_FLUSH_CHARS = 1 << 20;

    private final File file;
    private final StringBuilder pending = new StringBuilder();
    private final int columns;
    private final String columnNames;
    private final long startNanos = System.nanoTime();
    private long lastNanos = startNanos;
    private boolean headerDone = false;
    private String error = null;

    private RunLog(File file, String opMode, String[] columns) {
        this.file = file;
        this.columns = columns.length;
        StringBuilder names = new StringBuilder("t_s,dt_ms");
        for (String c : columns) names.append(',').append(c);
        this.columnNames = names.toString();
        pending.append("# build_commit=").append(buildCommit()).append('\n');
        pending.append("# opmode=").append(opMode).append('\n');
        pending.append("# start_wall=")
                .append(new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss.SSSZ", Locale.US).format(new Date())).append('\n');
        String dir = file.getParent();
        if (dir != null && !new File(dir).isDirectory() && !new File(dir).mkdirs()) error = "cannot create " + dir;
    }

    /**
     * Opens a log named {@code yyyyMMdd-HHmmss-<opMode>.csv} for the given columns (t_s and dt_ms come first by
     * themselves).
     */
    public static RunLog open(String opMode, String... columns) {
        String dir = System.getenv("FIC_LOG_DIR");
        if (dir == null || dir.isEmpty()) dir = DEFAULT_DIR;
        String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
        return new RunLog(new File(dir, stamp + "-" + opMode + ".csv"), opMode, columns);
    }

    /** A {@code # key=value} line; only before the first row. */
    public RunLog header(String key, Object value) {
        if (!headerDone) pending.append("# ").append(key).append('=').append(value).append('\n');
        return this;
    }

    /** One row: the values of the columns given to {@link #open}, in order. */
    public void row(Object... values) {
        if (!headerDone) {
            headerDone = true;
            pending.append(columnNames).append('\n');
        }
        long now = System.nanoTime();
        pending.append(String.format(Locale.US, "%.4f,%.2f", (now - startNanos) / 1e9, (now - lastNanos) / 1e6));
        lastNanos = now;
        for (int i = 0; i < columns; i++) {
            pending.append(',');
            Object v = i < values.length ? values[i] : "";
            if (v instanceof Double || v instanceof Float) pending.append(String.format(Locale.US, "%.4f", ((Number) v).doubleValue()));
            else pending.append(v);
        }
        pending.append('\n');
        if (pending.length() > AUTO_FLUSH_CHARS) flush();
    }

    /** Appends what is in memory to the file. Call it when the loop can afford a few milliseconds. */
    public void flush() {
        if (error != null || pending.length() == 0) return;
        try (Writer w = new FileWriter(file, true)) {
            w.write(pending.toString());
            pending.setLength(0);
        } catch (IOException e) {
            error = e.getMessage();
        }
    }

    /** Writes what is left. */
    public void close() {
        flush();
    }

    /** The file name, for the telemetry (so the run can be matched to its video). */
    public String fileName() {
        return file.getName();
    }

    /** Why the log is off, or null while it works. */
    public String error() {
        return error;
    }

    /**
     * The commit the APK was built from ({@code BuildConfig.GIT_COMMIT}, which TeamCode/build.gradle fills, with
     * "-dirty" when the build had uncommitted changes), or "unknown" when the build did not record one.
     */
    public static String buildCommit() {
        try {
            Object v = Class.forName("org.firstinspires.ftc.teamcode.BuildConfig").getField("GIT_COMMIT").get(null);
            return v == null ? "unknown" : v.toString();
        } catch (ReflectiveOperationException | RuntimeException e) {
            return "unknown";
        }
    }
}
