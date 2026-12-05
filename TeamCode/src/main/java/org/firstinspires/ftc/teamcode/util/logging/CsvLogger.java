package org.firstinspires.ftc.teamcode.util.logging;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Writes rows of numbers/strings to a CSV on the Control Hub so tuning runs can be analyzed later.
 * Files go to /sdcard/FIRST/data/14607/ and are named [name]_[yyyyMMdd_HHmmss].csv
 *
 * Pull them to a laptop with:  adb pull /sdcard/FIRST/data/14607/
 *
 * Never throws: if the file can't be opened, logging is silently disabled and isOpen() returns
 * false, so a full or missing SD card can't crash an OpMode mid-test.
 */
public class CsvLogger {

    public static final String FOLDER_NAME = "14607";
    // flush to disk every this many rows so a crash or a stopped OpMode loses at most a few rows
    public static final int FLUSH_EVERY_ROWS = 25;

    private BufferedWriter writer;
    private File file;
    private int rowsSinceFlush = 0;
    private boolean autoFlush = true;
    private int totalRows = 0;

    public CsvLogger(String name, String... columns) {
        try {
            File folder = new File(AppUtil.ROBOT_DATA_DIR, FOLDER_NAME);
            if (!folder.exists() && !folder.mkdirs()) return;

            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            file = new File(folder, name + "_" + stamp + ".csv");
            writer = new BufferedWriter(new FileWriter(file));
            writeRaw(join(columns));
        } catch (IOException | RuntimeException e) {
            writer = null;
        }
    }

    public boolean isOpen() { return writer != null; }

    public String getFileName() { return file == null ? "(not open)" : file.getName(); }

    public int getRowCount() { return totalRows; }

    /**
     * Adds one row. Doubles are written with 4 decimals, everything else with toString().
     * If the number of values doesn't match the header the row is still written, so nothing is lost.
     */
    public void log(Object... values) {
        if (writer == null) return;

        String[] cells = new String[values.length];
        for (int i = 0; i < values.length; i++) {
            Object value = values[i];
            if (value instanceof Double || value instanceof Float)
                cells[i] = String.format(Locale.US, "%.4f", ((Number) value).doubleValue());
            else
                cells[i] = String.valueOf(value);
        }
        writeRaw(join(cells));
        totalRows++;

        rowsSinceFlush++;
        if (autoFlush && rowsSinceFlush >= FLUSH_EVERY_ROWS) flush();
    }

    /** Turn off during time-critical moments (catapult swing) so a disk write can't stretch a loop. */
    public void setAutoFlush(boolean enabled) { autoFlush = enabled; }

    public void flush() {
        if (writer == null) return;
        try {
            writer.flush();
        } catch (IOException ignored) { }
        rowsSinceFlush = 0;
    }

    /** Call in the OpMode's cleanup (after the main loop). Safe to call twice. */
    public void close() {
        if (writer == null) return;
        try {
            writer.flush();
            writer.close();
        } catch (IOException ignored) { }
        writer = null;
    }

    private void writeRaw(String line) {
        try {
            writer.write(line);
            writer.newLine();
        } catch (IOException e) {
            writer = null; // stop trying after the first failure
        }
    }

    private static String join(String[] cells) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < cells.length; i++) {
            if (i > 0) sb.append(',');
            // commas would break the columns, so swap them for semicolons inside a cell
            sb.append(cells[i] == null ? "" : cells[i].replace(',', ';'));
        }
        return sb.toString();
    }
}
