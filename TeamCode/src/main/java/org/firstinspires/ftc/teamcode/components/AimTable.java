package org.firstinspires.ftc.teamcode.components;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * =====================================================================================
 *  AimTable  (v3, 2026-12-25)
 *  Turret lookup table: spots taught by hand (lookupAim teacher) where a shot went in.
 *  Each spot = robot X, Y (inches, Pedro) + the AIM DIRECTION ON THE FIELD (degrees),
 *  i.e. robot heading + turret angle. Storing the field direction (not the servo value)
 *  means a spot works whatever way the robot faces later.
 *
 *  Lookup (for auto-aim), RobotConstants.Aim:
 *   - Robot in the middle two tile rows (HOLD_Y_MIN..HOLD_Y_MAX): NaN = hold the turret.
 *   - Otherwise use only spots in the SAME zone (audience rows or far rows), so the two
 *     hive cells never mix. Blend the NEIGHBORS closest spots (closer = more weight),
 *     skipping any whose aim differs from the closest spot's by more than AGREE_DEG.
 *
 *  File: CSV on the Control Hub, one spot per line: x,y,aim_deg,heading_deg,tr
 *  (heading_deg and tr are kept for reference; only x, y, aim_deg are used).
 * =====================================================================================
 */
public class AimTable {

    public static class Spot {
        public final double x, y, aimDeg, headingDeg, tr;
        Spot(double x, double y, double aimDeg, double headingDeg, double tr) {
            this.x = x; this.y = y; this.aimDeg = aimDeg; this.headingDeg = headingDeg; this.tr = tr;
        }
    }

    public enum Zone { AUDIENCE, HOLD, FAR }

    private final String path;
    private final List<Spot> spots = new ArrayList<>();
    private String lastError = null;

    public AimTable(String path) {
        this.path = path;
    }

    /**
     * A table built into the code (e.g. config/AimSpotsRed.SPOTS) instead of a file.
     * Each row: x, y, aim_deg, heading_deg, tr. Don't call save() on it.
     */
    public static AimTable fromRows(String name, double[][] rows) {
        AimTable t = new AimTable(name);
        for (double[] r : rows) {
            if (r.length < 3) continue;
            t.spots.add(new Spot(r[0], r[1], wrap360(r[2]),
                    r.length > 3 ? r[3] : Double.NaN, r.length > 4 ? r[4] : Double.NaN));
        }
        return t;
    }

    // ---- Zones ----------------------------------------------------------------------

    public static Zone zoneOf(double y) {
        if (y < RobotConstants.Aim.HOLD_Y_MIN) return Zone.AUDIENCE;
        if (y > RobotConstants.Aim.HOLD_Y_MAX) return Zone.FAR;
        return Zone.HOLD;
    }

    // ---- Editing --------------------------------------------------------------------

    /** Add a spot. heading and turret angle in degrees. Returns false in the HOLD zone. */
    public boolean add(double x, double y, double headingDeg, double turretAngleDeg, double tr) {
        if (zoneOf(y) == Zone.HOLD) return false;
        spots.add(new Spot(x, y, wrap360(headingDeg + turretAngleDeg), wrap360(headingDeg), tr));
        return true;
    }

    /** Remove the most recently added spot. Returns false if empty. */
    public boolean removeLast() {
        if (spots.isEmpty()) return false;
        spots.remove(spots.size() - 1);
        return true;
    }

    public int size() { return spots.size(); }

    public int count(Zone zone) {
        int n = 0;
        for (Spot s : spots) if (zoneOf(s.y) == zone) n++;
        return n;
    }

    public List<Spot> getSpots() { return spots; }

    // ---- Lookup ---------------------------------------------------------------------

    /**
     * Aim direction on the field (degrees, 0..360) for a robot at (x, y), or NaN if the
     * turret should hold (middle rows, or no taught spots in this zone).
     */
    public double aimDegAt(double x, double y) {
        Zone zone = zoneOf(y);
        if (zone == Zone.HOLD) return Double.NaN;

        // Spots in the same zone, sorted by distance
        List<Spot> same = new ArrayList<>();
        for (Spot s : spots) if (zoneOf(s.y) == zone) same.add(s);
        if (same.isEmpty()) return Double.NaN;
        same.sort((a, b) -> Double.compare(dist(a, x, y), dist(b, x, y)));

        Spot closest = same.get(0);
        double sumX = 0, sumY = 0;
        int used = 0;
        for (Spot s : same) {
            if (used >= RobotConstants.Aim.NEIGHBORS) break;
            if (Math.abs(diffDeg(s.aimDeg, closest.aimDeg)) > RobotConstants.Aim.AGREE_DEG) continue;
            double w = 1.0 / Math.pow(dist(s, x, y) + 1.0, 2);   // closer = more weight
            sumX += w * Math.cos(Math.toRadians(s.aimDeg));         // blend as directions
            sumY += w * Math.sin(Math.toRadians(s.aimDeg));
            used++;
        }
        return wrap360(Math.toDegrees(Math.atan2(sumY, sumX)));
    }

    /**
     * Turret angle (degrees, -180..180, + = left) for a robot at (x, y) facing headingDeg,
     * or NaN if the turret should hold.
     */
    public double turretAngleAt(double x, double y, double headingDeg) {
        double aim = aimDegAt(x, y);
        if (Double.isNaN(aim)) return Double.NaN;
        return diffDeg(aim, headingDeg);
    }

    // ---- File -----------------------------------------------------------------------

    /** Load from the file (replaces what is in memory). Missing file = empty table. */
    public boolean load() {
        spots.clear();
        lastError = null;
        File f = new File(path);
        if (!f.exists()) return true;
        try (BufferedReader r = new BufferedReader(new FileReader(f))) {
            String line;
            while ((line = r.readLine()) != null) {
                line = line.trim();
                if (line.isEmpty() || line.startsWith("#") || line.startsWith("x")) continue;
                String[] p = line.split(",");
                if (p.length < 3) continue;
                double hx = Double.parseDouble(p[0].trim());
                double hy = Double.parseDouble(p[1].trim());
                double aim = Double.parseDouble(p[2].trim());
                double hd = p.length > 3 ? Double.parseDouble(p[3].trim()) : Double.NaN;
                double tr = p.length > 4 ? Double.parseDouble(p[4].trim()) : Double.NaN;
                spots.add(new Spot(hx, hy, aim, hd, tr));
            }
            return true;
        } catch (IOException | RuntimeException e) {
            lastError = "load failed: " + e.getMessage();
            return false;
        }
    }

    /** Write all spots to the file. */
    public boolean save() {
        lastError = null;
        File f = new File(path);
        File dir = f.getParentFile();
        if (dir != null && !dir.exists() && !dir.mkdirs()) {
            lastError = "can't create folder " + dir;
            return false;
        }
        try (PrintWriter w = new PrintWriter(new FileWriter(f, false))) {
            w.println("x,y,aim_deg,heading_deg,tr");
            for (Spot s : spots) {
                w.println(String.format(Locale.US, "%.2f,%.2f,%.2f,%.2f,%.4f",
                        s.x, s.y, s.aimDeg, s.headingDeg, s.tr));
            }
            return true;
        } catch (IOException e) {
            lastError = "save failed: " + e.getMessage();
            return false;
        }
    }

    public String getPath() { return path; }
    public String getLastError() { return lastError; }

    // ---- Small math -----------------------------------------------------------------

    private static double dist(Spot s, double x, double y) {
        return Math.hypot(s.x - x, s.y - y);
    }

    /** a - b, wrapped to -180..180. */
    public static double diffDeg(double a, double b) {
        double d = (a - b) % 360.0;
        if (d > 180) d -= 360;
        if (d <= -180) d += 360;
        return d;
    }

    public static double wrap360(double deg) {
        double d = deg % 360.0;
        return d < 0 ? d + 360.0 : d;
    }
}
