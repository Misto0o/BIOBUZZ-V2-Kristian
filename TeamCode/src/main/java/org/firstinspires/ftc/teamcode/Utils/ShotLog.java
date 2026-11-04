package org.firstinspires.ftc.teamcode.Utils;

import java.util.ArrayList;
import java.util.List;

// Moved out of ShooterLogic.java in Stage F5 (no behavior change).
/**
 * Logged shot points for the data-collection tuning OpMode (Stage F Part 3).
 * Each point is distance (in), flywheel speed (ticks/s) and hood position (0-1). Distances are
 * rounded to 0.1 in; logging the same rounded distance again REPLACES the old point, so the
 * printed lines never hold a duplicate distance (DistanceTable.addPoint would throw on one).
 * Lines are sorted by distance and formatted with Locale.US, ready to paste into ShotTables.
 */
public final class ShotLog {

    private static final class Point {
        final double distIn, tps, hoodPos;

        Point(double distIn, double tps, double hoodPos) {
            this.distIn = distIn;
            this.tps = tps;
            this.hoodPos = hoodPos;
        }
    }

    private final List<Point> points = new ArrayList<>();   // sorted by distIn
    private final List<Double> order = new ArrayList<>();   // rounded distances, in logging order

    /**
     * Adds a point (distance rounded to 0.1 in).
     * @return true if it replaced a point at the same rounded distance
     * @throws IllegalArgumentException if distIn is not finite or < 0, tps is not finite or <= 0,
     *         or hoodPos is not finite or outside 0-1
     */
    public boolean add(double distIn, double tps, double hoodPos) {
        if (!isFinite(distIn) || distIn < 0) {
            throw new IllegalArgumentException("distIn must be finite >= 0, got " + distIn);
        }
        if (!isFinite(tps) || tps <= 0) throw new IllegalArgumentException("tps must be finite > 0, got " + tps);
        if (!isFinite(hoodPos) || hoodPos < 0 || hoodPos > 1) {
            throw new IllegalArgumentException("hoodPos must be within 0-1, got " + hoodPos);
        }
        double d = roundDist(distIn);
        boolean replaced = removeAt(d);
        int i = 0;
        while (i < points.size() && points.get(i).distIn < d) i++;
        points.add(i, new Point(d, tps, hoodPos));
        order.add(d);
        return replaced;
    }

    /** Removes the most recently logged point. @return false if the log is empty */
    public boolean undo() {
        if (order.isEmpty()) return false;
        removeAt(order.get(order.size() - 1));
        return true;
    }

    public int size() { return points.size(); }

    /** "t.addPoint(dist, tps);" lines for ShotTables.loadSpeed, sorted by distance. */
    public List<String> speedLines() {
        List<String> out = new ArrayList<>();
        for (Point p : points) out.add(String.format(java.util.Locale.US, "t.addPoint(%.1f, %.0f);", p.distIn, p.tps));
        return out;
    }

    /** "t.addPoint(dist, hood);" lines for ShotTables.loadHood, sorted by distance. */
    public List<String> hoodLines() {
        List<String> out = new ArrayList<>();
        for (Point p : points) out.add(String.format(java.util.Locale.US, "t.addPoint(%.1f, %.3f);", p.distIn, p.hoodPos));
        return out;
    }

    /** Distance rounded to 0.1 in, as used in the lines. */
    public static double roundDist(double distIn) {
        return Math.round(distIn * 10.0) / 10.0;
    }

    private boolean removeAt(double d) {
        boolean found = false;
        for (int i = 0; i < points.size(); i++) {
            if (points.get(i).distIn == d) {
                points.remove(i);
                found = true;
                break;
            }
        }
        order.remove(Double.valueOf(d));
        return found;
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
