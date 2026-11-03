package org.firstinspires.ftc.teamcode.Utils;

/**
 * HIVE target selector for V2 turret aiming (Stage B): pure logic, no hardware,
 * unit-tested on a PC. NOT verified on the robot.
 *
 * Each alliance's HIVE has 2 CELLs (index 0 and 1). Exactly one CELL per HIVE is
 * "up" at a time, and only the up CELL is a legal shot target.
 *
 * Target points start UNSET (explicit flag, never (0,0)). Their V2 field
 * coordinates are UNKNOWN and must be measured; none are hardcoded here.
 * The up CELL is toggled by the driver for now.
 */
public final class HiveTargets {

    /** Result of {@link #getTarget}. Check {@link #isPresent()} before reading x/y. */
    public static final class Target {
        private final boolean present;
        private final int cell;
        private final double x, y;

        private Target(boolean present, int cell, double x, double y) {
            this.present = present;
            this.cell = cell;
            this.x = x;
            this.y = y;
        }

        /** False when the up CELL's point has not been set: there is no target. */
        public boolean isPresent() { return present; }

        /** Which CELL (0 or 1) is up. Valid even when there is no target. */
        public int cell() { return cell; }

        /** @throws IllegalStateException if there is no target */
        public double x() {
            requirePresent();
            return x;
        }

        /** @throws IllegalStateException if there is no target */
        public double y() {
            requirePresent();
            return y;
        }

        private void requirePresent() {
            if (!present) {
                throw new IllegalStateException("No target: up CELL " + cell + " point is unset");
            }
        }

        @Override
        public String toString() {
            return present
                    ? "Target{cell=" + cell + ", x=" + x + ", y=" + y + "}"
                    : "Target{cell=" + cell + ", NONE}";
        }
    }

    // Indexed [alliance][cell]; alliance 0 = BLUE, 1 = RED.
    private final boolean[][] set = new boolean[2][2];
    private final double[][] xs = new double[2][2];
    private final double[][] ys = new double[2][2];

    private final int[] initialUp = new int[2];
    private final int[] up = new int[2];

    /**
     * @param initialUpCellBlue which BLUE CELL (0 or 1) is up at the start
     * @param initialUpCellRed  which RED CELL (0 or 1) is up at the start
     * @throws IllegalArgumentException if either value is not 0 or 1
     */
    public HiveTargets(int initialUpCellBlue, int initialUpCellRed) {
        initialUp[0] = checkCell(initialUpCellBlue);
        initialUp[1] = checkCell(initialUpCellRed);
        reset();
    }

    /**
     * Sets one CELL's target point in field inches (0-144 frame, same as Pinpoint).
     * @throws IllegalArgumentException if cell is not 0/1 or x/y is NaN or infinite
     */
    public void setTarget(Aliance alliance, int cell, double x, double y) {
        int a = index(alliance);
        int c = checkCell(cell);
        if (!isFinite(x) || !isFinite(y)) {
            throw new IllegalArgumentException("Target coordinates must be finite: x=" + x + ", y=" + y);
        }
        xs[a][c] = x;
        ys[a][c] = y;
        set[a][c] = true;
    }

    /** True if this CELL's point has been set. */
    public boolean isTargetSet(Aliance alliance, int cell) {
        return set[index(alliance)][checkCell(cell)];
    }

    /** Which CELL (0 or 1) is up for this alliance. */
    public int getUpCell(Aliance alliance) {
        return up[index(alliance)];
    }

    /** Flips this alliance's up CELL (e.g. after the HIVE tips). */
    public void toggle(Aliance alliance) {
        int a = index(alliance);
        up[a] = 1 - up[a];
    }

    /** Puts both alliances back to their initial up CELL. Does NOT clear target points. */
    public void reset() {
        up[0] = initialUp[0];
        up[1] = initialUp[1];
    }

    /** The up CELL's point for this alliance, or a "no target" result if that point is unset. */
    public Target getTarget(Aliance alliance) {
        int a = index(alliance);
        int c = up[a];
        if (!set[a][c]) {
            return new Target(false, c, Double.NaN, Double.NaN);
        }
        return new Target(true, c, xs[a][c], ys[a][c]);
    }

    private static int index(Aliance alliance) {
        if (alliance == null) throw new IllegalArgumentException("alliance must not be null");
        return alliance == Aliance.BLUE ? 0 : 1;
    }

    private static int checkCell(int cell) {
        if (cell != 0 && cell != 1) {
            throw new IllegalArgumentException("cell must be 0 or 1, got " + cell);
        }
        return cell;
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
