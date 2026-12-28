package org.firstinspires.ftc.teamcode.components;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;

/*
 * =====================================================================================
 *  ShotLog  (v3, 2026-12-26)
 *  Adds one row per shot to a CSV file on the Control Hub (e.g.
 *  /sdcard/FIRST/biobuzz/shots_red.csv). One file that keeps growing: every run adds to
 *  the end, nothing is overwritten. The header line is written when the file is new.
 *  Shot numbers carry on from the rows already in the file.
 *
 *  Get the file off the hub the same way as aim_red.csv. To start a fresh log, delete or
 *  rename the file on the hub; the next run makes a new one.
 *
 *  Only touches the file when save() is called (once per button press), never every loop.
 *
 *  2026-12-27: if the file's header line is not the same as the columns given (columns
 *  were added), the old file is RENAMED to <name>_before_<date_time>.csv and a new file
 *  starts, so old and new rows never mix. getNote() says when this happened.
 * =====================================================================================
 */
public class ShotLog {

    private final File file;
    private final String[] columns;
    private int shots;                 // rows in the file (data lines, not the header)
    private String lastError = null;
    private String note = null;

    /** Opens (or prepares) the log. columns = header names, in the order save() gets them. */
    public ShotLog(String path, String... columns) {
        this.file = new File(path);
        this.columns = columns;
        moveAsideIfColumnsChanged();
        this.shots = countRows();
    }

    /** Appends one row (values in the same order as the columns). Returns the shot number, or -1. */
    public int save(Object... values) {
        File dir = file.getParentFile();
        if (dir != null && !dir.exists() && !dir.mkdirs()) {
            lastError = "can't make folder " + dir;
            return -1;
        }
        boolean isNew = !file.exists() || file.length() == 0;
        try (PrintWriter w = new PrintWriter(new FileWriter(file, true))) {
            if (isNew) w.println(String.join(",", columns));
            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < values.length; i++) {
                if (i > 0) sb.append(',');
                sb.append(cell(values[i]));
            }
            w.println(sb);
            if (w.checkError()) throw new IOException("write error");
            shots++;
            lastError = null;
            return shots;
        } catch (IOException e) {
            lastError = "save failed: " + e.getMessage();
            return -1;
        }
    }

    /** The next row's shot number (rows already in the file + 1). */
    public int nextShotNumber() { return shots + 1; }

    public int getShots() { return shots; }

    public String getLastError() { return lastError; }

    public String getPath() { return file.getPath(); }

    /** Set when an old file with different columns was renamed at start (else null). */
    public String getNote() { return note; }

    // ---------------------------------------------------------------------------------

    /** Numbers with up to 3 decimals, text with commas / quotes made safe for CSV. */
    private static String cell(Object v) {
        if (v == null) return "";
        if (v instanceof Double || v instanceof Float) {
            double d = ((Number) v).doubleValue();
            if (Double.isNaN(d)) return "";
            String s = String.format(java.util.Locale.US, "%.3f", d);
            s = s.replaceAll("0+$", "");
            return s.endsWith(".") ? s.substring(0, s.length() - 1) : s;
        }
        String s = v.toString();
        if (s.contains(",") || s.contains("\"")) s = "\"" + s.replace("\"", "\"\"") + "\"";
        return s;
    }

    /** If the file exists with a different header, rename it so a new file starts. */
    private void moveAsideIfColumnsChanged() {
        if (!file.exists() || file.length() == 0) return;
        String header;
        try (BufferedReader r = new BufferedReader(new FileReader(file))) {
            header = r.readLine();
        } catch (IOException e) {
            return;
        }
        if (String.join(",", columns).equals(header)) return;
        String name = file.getName();
        String base = name.endsWith(".csv") ? name.substring(0, name.length() - 4) : name;
        String stamp = new java.text.SimpleDateFormat("yyyyMMdd_HHmmss", java.util.Locale.US)
                .format(new java.util.Date());
        File old = new File(file.getParentFile(), base + "_before_" + stamp + ".csv");
        note = file.renameTo(old)
                ? "columns changed: old log renamed to " + old.getName()
                : "columns changed but could not rename the old log";
    }

    /** Data rows already in the file (all lines minus the header), 0 if none. */
    private int countRows() {
        if (!file.exists()) return 0;
        int lines = 0;
        try (BufferedReader r = new BufferedReader(new FileReader(file))) {
            while (r.readLine() != null) lines++;
        } catch (IOException e) {
            return 0;
        }
        return Math.max(0, lines - 1);
    }
}
