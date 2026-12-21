// ════════════════════════════════════════════════════════════════════════
// TURRET SYSTEM (one file per mechanism, Run 2 consolidation: pure refactor, no behavior change)
//
// Replaces these old files (their code is moved here unchanged, as public static nested classes):
//   - Utils/TurretLogic.java -> TurretSystem.TurretLogic (TurretAiming, TurretControl, TurretTuning)
//   - robot/TurretHardware.java -> TurretSystem.TurretHardware (TurretServos, AnalogTurretEncoder)
//
// robot/Turret.java (legacy DECODE turret) is NOT part of this file and is unchanged.
//
// Layout: "SECTION: PURE LOGIC, NO HARDWARE" first, then "SECTION: HARDWARE".
// Search a title in capitals (for example "TURRET SYSTEM") to jump between parts.
// ════════════════════════════════════════════════════════════════════════
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Utils.Aliance;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretAiming.TurretAim;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.GuardConfig;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.GuardStatus;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.RawAngleSource;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.TurretController;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.TurretEncoderTracker;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretLogic.TurretControl.TurretLoop;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * V2 turret: pure logic (TurretLogic) and hardware (TurretHardware) in one file.
 * Named TurretSystem because robot/Turret.java (the legacy DECODE turret) keeps its name:
 * Vision/Limelight.java imports it and is not edited.
 */
public final class TurretSystem {

    /** Not instantiable: a holder for the nested classes below. */
    private TurretSystem() {}

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: PURE LOGIC, NO HARDWARE
    // No SDK hardware type (com.qualcomm, HardwareMap, DcMotor, Servo, DigitalChannel, ...) may be
    // used from here to the next "SECTION: HARDWARE" line, so this logic stays unit-testable on a PC.
    // Checked by MatchRuleSourceTest.pureLogicSectionsHaveNoHardwareTypes.
    // ════════════════════════════════════════════════════════════════════════

    // ────────────────────────────────────────────────────────────────────────
    // TURRET LOGIC   (was Utils/TurretLogic.java)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * TURRET LOGIC
     *
     * V2 turret logic in one file: where to aim (TurretAiming), the angle tracker / PD controller /
     * control loop and its guards (TurretControl), and the turret tuning tools (TurretTuning).
     * Pure logic, no hardware imports, unit-tested on a PC. NOT verified on the robot.
     *
     * Merged (no behavior change) from Utils/TurretAiming.java, Utils/TurretControl.java and
     * Utils/TurretTuning.java. Each is kept, unchanged and with the same name, as a public static
     * nested class, so code uses TurretLogic.TurretAiming.TurretAim (or imports it).
     * Search for a banner title ("TURRET AIMING", "TURRET CONTROL", "TURRET TUNING") to jump.
     */
    public static final class TurretLogic {

        /** Not instantiable: a holder for the nested classes below. */
        private TurretLogic() {}

        // ════════════════════════════════════════════════════════════════════════
        // TURRET AIMING   (was Utils/TurretAiming.java)
        // ════════════════════════════════════════════════════════════════════════

        /**
         * V2 turret aiming: where the turret should point. Pure logic, no hardware, unit-tested
         * on a PC. NOT verified on the robot.
         *
         * Merged file (no behavior change): TurretAim (Stage A), HiveTargets (Stage B),
         * TurretTargetSelector (Stage D), each kept unchanged as a static nested class.
         */
        public static final class TurretAiming {

            /** Not instantiable: static members only. */
            private TurretAiming() {}

            /**
             * Turret aiming math for V2 (Stage A): pure math, no hardware, unit-tested on a PC.
             * NOT verified on the robot.
             *
             * Conventions:
             * - Field coordinates in inches, 0-144 frame (same as Pinpoint).
             * - Robot heading in degrees, 0 = +x, counter-clockwise positive.
             * - Pivot offset is in the robot frame: forward = robot +x, left = robot +y.
             * - Output turret angle is RELATIVE to robot forward, degrees, counter-clockwise
             *   positive, normalized to (-180, 180].
             *
             * The pivot offset, turret limits and target coordinates are always parameters.
             * Their V2 values are UNKNOWN and must be measured; nothing is hardcoded here.
             * Mapping these angles to the turret encoder/motor belongs to the hardware stage.
             */
            public static final class TurretAim {

                /** Not instantiable: static members only. */
                private TurretAim() {}

                /** Result of {@link #chooseReachable}. */
                public static final class Choice {
                    /** Turret angle to command, degrees (may be outside (-180, 180] if limits allow). */
                    public final double angleDeg;
                    /**
                     * False when no equivalent of the desired angle fits; angleDeg is then the nearest limit,
                     * or NaN if the desired angle or a limit is not finite (review R3).
                     */
                    public final boolean reachable;

                    /** Builds a choice: the turret angle to command and whether it is inside the limits. */
                    public Choice(double angleDeg, boolean reachable) {
                        this.angleDeg = angleDeg;
                        this.reachable = reachable;
                    }

                    /** Short text for telemetry and test messages. */
                    @Override
                    public String toString() {
                        return "Choice{angleDeg=" + angleDeg + ", reachable=" + reachable + "}";
                    }
                }

                /**
                 * Turret angle relative to robot forward that points the pivot at the target.
                 * If the target is exactly on the pivot, atan2(0, 0) = 0, so this returns -heading (normalized).
                 *
                 * @return degrees, counter-clockwise positive, in (-180, 180]
                 */
                public static double aimAngleDeg(double robotX, double robotY, double robotHeadingDeg,
                                                 double pivotForwardIn, double pivotLeftIn,
                                                 double targetX, double targetY) {
                    double h = Math.toRadians(robotHeadingDeg);
                    double px = pivotX(robotX, h, pivotForwardIn, pivotLeftIn);
                    double py = pivotY(robotY, h, pivotForwardIn, pivotLeftIn);
                    double fieldAngleDeg = Math.toDegrees(Math.atan2(targetY - py, targetX - px));
                    return normalizeDeg(fieldAngleDeg - robotHeadingDeg);
                }

                /**
                 * Shot distance (Stage F5): turret pivot to this alliance's up CELL, inches. Never throws for
                 * unset values: NaN if the CELL point or the pivot offset is unset. Used by V2TeleOp and the
                 * shooter tuning OpMode, so both measure distance the same way.
                 * @throws IllegalArgumentException if hive or alliance is null
                 */
                public static double distanceToUpCellIn(double robotX, double robotY, double robotHeadingDeg,
                                                        double pivotForwardIn, double pivotLeftIn,
                                                        HiveTargets hive, Aliance alliance) {
                    if (hive == null) throw new IllegalArgumentException("hive must not be null");
                    HiveTargets.Target t = hive.getTarget(alliance);
                    if (!t.isPresent() || Double.isNaN(pivotForwardIn) || Double.isNaN(pivotLeftIn)) return Double.NaN;
                    return distanceToTargetIn(robotX, robotY, robotHeadingDeg, pivotForwardIn, pivotLeftIn, t.x(), t.y());
                }

                /** Straight-line distance in inches from the turret pivot to the target. */
                public static double distanceToTargetIn(double robotX, double robotY, double robotHeadingDeg,
                                                        double pivotForwardIn, double pivotLeftIn,
                                                        double targetX, double targetY) {
                    double h = Math.toRadians(robotHeadingDeg);
                    double px = pivotX(robotX, h, pivotForwardIn, pivotLeftIn);
                    double py = pivotY(robotY, h, pivotForwardIn, pivotLeftIn);
                    return Math.hypot(targetX - px, targetY - py);
                }

                /**
                 * Picks a turret angle the turret can physically reach.
                 * Candidates are EVERY equivalent desired + k * 360 (any integer k, review Run 3: before,
                 * only k = -1, 0, 1, which missed e.g. limits [400, 700] with desired -170 -> 550).
                 * Of those inside [minDeg, maxDeg], returns the one closest to currentDeg (reachable = true);
                 * ties, or a non-finite currentDeg, go to the smallest |k|, then k > 0 (the old order:
                 * desired, desired + 360, desired - 360). If none fits, returns the limit nearest to any
                 * equivalent (reachable = false), same tie rule.
                 * Non-finite desiredDeg, minDeg or maxDeg: angleDeg NaN, reachable false (review R3).
                 *
                 * @throws IllegalArgumentException if minDeg > maxDeg
                 */
                public static Choice chooseReachable(double desiredDeg, double currentDeg,
                                                     double minDeg, double maxDeg) {
                    if (minDeg > maxDeg) {
                        throw new IllegalArgumentException("minDeg (" + minDeg + ") > maxDeg (" + maxDeg + ")");
                    }
                    if (!finite(desiredDeg) || !finite(minDeg) || !finite(maxDeg)) {
                        return new Choice(Double.NaN, false);
                    }
                    // kLo = smallest k with desired + k*360 >= min; kHi = largest k with desired + k*360 <= max.
                    // One correction step each guards against floating-point rounding in floor / ceil.
                    long kLo = (long) Math.ceil((minDeg - desiredDeg) / 360.0);
                    if (equivalent(desiredDeg, kLo) < minDeg) kLo++;
                    else if (equivalent(desiredDeg, kLo - 1) >= minDeg) kLo--;
                    long kHi = (long) Math.floor((maxDeg - desiredDeg) / 360.0);
                    if (equivalent(desiredDeg, kHi) > maxDeg) kHi--;
                    else if (equivalent(desiredDeg, kHi + 1) <= maxDeg) kHi++;

                    if (kLo <= kHi) {
                        long k;
                        if (finite(currentDeg)) {
                            double kReal = (currentDeg - desiredDeg) / 360.0;
                            long below = clampK((long) Math.floor(kReal), kLo, kHi);
                            long above = clampK((long) Math.ceil(kReal), kLo, kHi);
                            double gapBelow = Math.abs(equivalent(desiredDeg, below) - currentDeg);
                            double gapAbove = Math.abs(equivalent(desiredDeg, above) - currentDeg);
                            k = gapBelow < gapAbove ? below : gapAbove < gapBelow ? above : preferredK(below, above);
                        } else {
                            k = clampK(0, kLo, kHi); // smallest |k| in range (0 if it fits, else the end nearest 0)
                        }
                        return new Choice(equivalent(desiredDeg, k), true);
                    }

                    // None fits (the range is narrower than one turn and falls between two equivalents):
                    // kLo's equivalent is above max, kLo - 1's is below min.
                    double gapMax = equivalent(desiredDeg, kLo) - maxDeg;
                    double gapMin = minDeg - equivalent(desiredDeg, kLo - 1);
                    boolean useMax = gapMax < gapMin || (gapMax == gapMin && preferredK(kLo - 1, kLo) == kLo);
                    return new Choice(useMax ? maxDeg : minDeg, false);
                }

                /** The desired angle shifted by k full turns (k * 360 degrees). */
                private static double equivalent(double desiredDeg, long k) {
                    return desiredDeg + k * 360.0;
                }

                /** Clamps k into [lo, hi]. */
                private static long clampK(long k, long lo, long hi) {
                    return Math.max(lo, Math.min(hi, k));
                }

                /** Tie rule: smaller |k| first, then the positive one (the old candidate order). */
                private static long preferredK(long a, long b) {
                    if (Math.abs(a) != Math.abs(b)) return Math.abs(a) < Math.abs(b) ? a : b;
                    return Math.max(a, b);
                }

                /** True if v is neither NaN nor infinite. */
                private static boolean finite(double v) {
                    return !Double.isNaN(v) && !Double.isInfinite(v);
                }

                /** Normalizes an angle in degrees to (-180, 180]. */
                public static double normalizeDeg(double deg) {
                    double a = deg % 360.0;
                    if (a <= -180.0) a += 360.0;
                    else if (a > 180.0) a -= 360.0;
                    return a;
                }

                /** Field x of the turret pivot from the robot pose and the pivot offset (forward, left). */
                private static double pivotX(double robotX, double hRad, double fwd, double left) {
                    return robotX + fwd * Math.cos(hRad) - left * Math.sin(hRad);
                }

                /** Field y of the turret pivot from the robot pose and the pivot offset (forward, left). */
                private static double pivotY(double robotY, double hRad, double fwd, double left) {
                    return robotY + fwd * Math.sin(hRad) + left * Math.cos(hRad);
                }
            }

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
            public static final class HiveTargets {

                /** Result of {@link #getTarget}. Check {@link #isPresent()} before reading x/y. */
                public static final class Target {
                    private final boolean present;
                    private final int cell;
                    private final double x, y;

                    /** Builds a target: present flag, up cell and its field point. */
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

                    /** Throws IllegalStateException when this target is not present. */
                    private void requirePresent() {
                        if (!present) {
                            throw new IllegalStateException("No target: up CELL " + cell + " point is unset");
                        }
                    }

                    /** Short text for telemetry and test messages. */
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

                // ── V2 field setup (Stage F5: moved here from V2TeleOp, shared with the tuning OpMode) ──
                /** Which CELL (0 or 1) of each alliance's HIVE is up at the start. UNVERIFIED placeholders. */
                public static final int V2_INITIAL_UP_CELL_BLUE = 0;
                public static final int V2_INITIAL_UP_CELL_RED  = 0;

                /**
                 * The V2 HIVE targets used by V2TeleOp and the shooter tuning OpMode.
                 * The 4 CELL target coordinates are UNSET (UNVERIFIED). When measured, add them here:
                 *   h.setTarget(Aliance.BLUE, 0, x, y); h.setTarget(Aliance.BLUE, 1, x, y);
                 *   h.setTarget(Aliance.RED,  0, x, y); h.setTarget(Aliance.RED,  1, x, y);
                 */
                public static HiveTargets createV2() {
                    HiveTargets h = new HiveTargets(V2_INITIAL_UP_CELL_BLUE, V2_INITIAL_UP_CELL_RED);
                    // CELL points UNSET (UNVERIFIED): none set yet.
                    return h;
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

                /** Array index for an alliance (BLUE = 0, RED = 1); rejects null. */
                private static int index(Aliance alliance) {
                    if (alliance == null) throw new IllegalArgumentException("alliance must not be null");
                    return alliance == Aliance.BLUE ? 0 : 1;
                }

                /** Checks that an up cell is 0 or 1. */
                private static int checkCell(int cell) {
                    if (cell != 0 && cell != 1) {
                        throw new IllegalArgumentException("cell must be 0 or 1, got " + cell);
                    }
                    return cell;
                }

                /** True if v is neither NaN nor infinite. */
                private static boolean isFinite(double v) {
                    return !Double.isNaN(v) && !Double.isInfinite(v);
                }
            }

            /**
             * Decides where the V2 turret should point this loop (Stage D): pure logic, no hardware,
             * unit-tested on a PC. NOT verified on the robot.
             *
             * Checks run in a fixed order and the first match wins:
             *   1. INTAKE mode                         -> PARKED       (target = HOME_ANGLE_DEG)
             *   2. not homed (or angle not finite)     -> NOT_HOMED    (target = NaN)
             *   3. limits NaN/infinite or min > max    -> LIMITS_UNSET (target = NaN)
             *   4. pivot offset NaN/infinite           -> PIVOT_UNSET  (target = NaN)
             *   5. up CELL point unset, or pose bad    -> NO_TARGET    (target = NaN)
             *   6. aim angle outside the limits        -> UNREACHABLE  (target = nearest limit)
             *   7. otherwise                           -> OK           (target = reachable aim angle)
             *
             * The target point only ever comes from HiveTargets, so it never aims at (0,0) or a guess.
             */
            public static final class TurretTargetSelector {

                /** Not instantiable: static members only. */
                private TurretTargetSelector() {}

                /** Selector status: why there is (or is not) a target angle. */
                public enum Status { OK, NOT_HOMED, NO_TARGET, LIMITS_UNSET, PIVOT_UNSET, UNREACHABLE, PARKED }

                /** Selector result: a status and the target angle (NaN when there is none). */
                public static final class Result {
                    public final Status status;
                    /** Turret degrees (CCW+, 0 = robot forward), or NaN when there is no target. */
                    public final double targetDeg;

                    /** Builds a result from a status and a target angle. */
                    private Result(Status status, double targetDeg) {
                        this.status = status;
                        this.targetDeg = targetDeg;
                    }

                    /** Short text for telemetry and test messages. */
                    @Override
                    public String toString() {
                        return "Result{" + status + ", targetDeg=" + targetDeg + "}";
                    }
                }

                /**
                 * @param robotX, robotY  field inches (0-144, same frame as Pinpoint)
                 * @param robotHeadingDeg Pinpoint heading in degrees
                 * @param minDeg, maxDeg  turret software limits (NaN = unset)
                 * @param currentDeg      current turret angle (only used when homed)
                 * @throws IllegalArgumentException if mode, alliance or hive is null
                 */
                public static Result select(RobotMode mode,
                                            double robotX, double robotY, double robotHeadingDeg,
                                            Aliance alliance, HiveTargets hive,
                                            double pivotForwardIn, double pivotLeftIn,
                                            double minDeg, double maxDeg,
                                            double currentDeg, boolean homed) {
                    if (mode == null) throw new IllegalArgumentException("mode must not be null");
                    if (alliance == null) throw new IllegalArgumentException("alliance must not be null");
                    if (hive == null) throw new IllegalArgumentException("hive must not be null");

                    if (mode == RobotMode.INTAKE) {
                        return new Result(Status.PARKED, TurretEncoderTracker.HOME_ANGLE_DEG);
                    }
                    if (!homed || !isFinite(currentDeg)) {
                        return none(Status.NOT_HOMED);
                    }
                    if (!isFinite(minDeg) || !isFinite(maxDeg) || minDeg > maxDeg) {
                        return none(Status.LIMITS_UNSET);
                    }
                    if (!isFinite(pivotForwardIn) || !isFinite(pivotLeftIn)) {
                        return none(Status.PIVOT_UNSET);
                    }
                    HiveTargets.Target t = hive.getTarget(alliance);
                    if (!t.isPresent() || !isFinite(robotX) || !isFinite(robotY) || !isFinite(robotHeadingDeg)) {
                        return none(Status.NO_TARGET);
                    }

                    double desired = TurretAim.aimAngleDeg(robotX, robotY, robotHeadingDeg,
                            pivotForwardIn, pivotLeftIn, t.x(), t.y());
                    TurretAim.Choice c = TurretAim.chooseReachable(desired, currentDeg, minDeg, maxDeg);
                    return new Result(c.reachable ? Status.OK : Status.UNREACHABLE, c.angleDeg);
                }

                /** A result with no target angle (NaN) for the given status. */
                private static Result none(Status s) {
                    return new Result(s, Double.NaN);
                }

                /** True if v is neither NaN nor infinite. */
                private static boolean isFinite(double v) {
                    return !Double.isNaN(v) && !Double.isInfinite(v);
                }
            }
        }

        // ════════════════════════════════════════════════════════════════════════
        // TURRET CONTROL   (was Utils/TurretControl.java)
        // ════════════════════════════════════════════════════════════════════════

        /**
         * V2 turret control: angle tracking, PD control and the control loop. Pure logic, no
         * hardware, unit-tested on a PC. NOT verified on the robot.
         *
         * Merged file (no behavior change): RawAngleSource, PowerOutput, TurretEncoderTracker,
         * TurretController, TurretLoop (Stage C, D1), each kept unchanged as a nested type.
         * Review Fix 3 added GuardConfig and GuardStatus, and the runaway / stale guard inside TurretLoop.
         */
        public static final class TurretControl {

            /** Not instantiable: static members only. */
            private TurretControl() {}

            /**
             * A raw absolute-encoder reading in degrees (0-360), from any kind of sensor.
             * Keeps the turret math hardware-free: the hardware wrapper implements this for
             * whatever the V2 encoder turns out to be (sensor type UNVERIFIED).
             */
            public interface RawAngleSource {
                /** Raw encoder angle in degrees, 0-360. Return NaN if the reading is unavailable. */
                double readRawDegrees();
            }

            /**
             * Where a control loop sends its power (-1 to 1). Keeps the loop logic hardware-free:
             * the hardware class implements this (e.g. setting several servos to the same power).
             */
            public interface PowerOutput {
                void setPower(double power);
            }

            /**
             * Turns a raw absolute-encoder angle (0-360) into a turret angle, for an encoder
             * geared faster than the turret (Stage C, pure logic). NOT verified on the robot.
             *
             * Why tracking + homing is needed: with a 100T:16T pulley the encoder turns 6.25 times
             * per turret turn, so the same raw reading repeats every 360 / 6.25 = 57.6 deg of turret.
             * One reading can't tell which 57.6 deg section the turret is in. This class counts encoder
             * motion from a known position instead, and that count is lost on power-up, so the turret
             * must be homed with {@link #setHome} every time. Before homing, the angle is NaN (never a guess).
             *
             * update() must run every loop: shortest-path unwrapping fails if the encoder moves more than
             * 180 encoder deg (180 / ratio = 28.8 turret deg at 6.25:1) between two updates.
             *
             * Turret angle is degrees, counter-clockwise positive, 0 = robot forward (same as TurretAim),
             * and continuous (not wrapped), so it can go past +/-180 if the turret's limits allow.
             */
            public static final class TurretEncoderTracker {

                /** Encoder turns per turret turn for a 100T turret pulley and 16T encoder pulley. */
                public static final double DEFAULT_RATIO = 100.0 / 16.0;

                /**
                 * Turret angle when homed: turret facing robot-forward (the intake side).
                 * UNVERIFIED on V2.
                 */
                public static final double HOME_ANGLE_DEG = 0.0;

                /**
                 * Saved homed state for handing off between OpModes (e.g. AUTO to TELEOP).
                 * Check {@link #isPresent()} before reading values.
                 */
                public static final class Snapshot {
                    /** "No snapshot": the tracker was not homed. */
                    public static final Snapshot NONE = new Snapshot(false, Double.NaN, Double.NaN);

                    private final boolean present;
                    private final double turretAngleDeg;
                    private final double rawDeg;

                    /** Builds a snapshot: homed flag, turret angle and raw encoder angle. */
                    private Snapshot(boolean present, double turretAngleDeg, double rawDeg) {
                        this.present = present;
                        this.turretAngleDeg = turretAngleDeg;
                        this.rawDeg = rawDeg;
                    }

                    /** True if the tracker was homed when this snapshot was taken. */
                    public boolean isPresent() { return present; }

                    /** @throws IllegalStateException if this is NONE */
                    public double turretAngleDeg() {
                        requirePresent();
                        return turretAngleDeg;
                    }

                    /** Raw encoder reading (0-360) when saved. @throws IllegalStateException if this is NONE */
                    public double rawDeg() {
                        requirePresent();
                        return rawDeg;
                    }

                    /** Throws IllegalStateException when the tracker was not homed. */
                    private void requirePresent() {
                        if (!present) throw new IllegalStateException("No snapshot: tracker was not homed");
                    }

                    /** Short text for telemetry and test messages. */
                    @Override
                    public String toString() {
                        return present
                                ? "Snapshot{turretAngleDeg=" + turretAngleDeg + ", rawDeg=" + rawDeg + "}"
                                : "Snapshot{NONE}";
                    }
                }

                private final double ratio;
                private final int sign;

                private boolean hasReading = false;
                private boolean lastReadingValid = false;
                private double lastRawDeg = 0;
                private double unwrappedEncoderDeg = 0;

                private boolean homed = false;
                private double offsetDeg = 0;

                /**
                 * @param encoderTurnsPerTurretTurn e.g. {@link #DEFAULT_RATIO}; must be finite and > 0
                 * @param sign +1 or -1, so that turret angle increases counter-clockwise (direction UNVERIFIED)
                 */
                public TurretEncoderTracker(double encoderTurnsPerTurretTurn, int sign) {
                    if (Double.isNaN(encoderTurnsPerTurretTurn) || Double.isInfinite(encoderTurnsPerTurretTurn)
                            || encoderTurnsPerTurretTurn <= 0) {
                        throw new IllegalArgumentException("ratio must be finite and > 0, got " + encoderTurnsPerTurretTurn);
                    }
                    if (sign != 1 && sign != -1) {
                        throw new IllegalArgumentException("sign must be +1 or -1, got " + sign);
                    }
                    this.ratio = encoderTurnsPerTurretTurn;
                    this.sign = sign;
                }

                /**
                 * Feed the latest raw encoder reading (degrees). Call every loop.
                 * Values outside 0-360 are wrapped into it. NaN/infinite readings are ignored.
                 */
                public void update(double rawDeg) {
                    if (Double.isNaN(rawDeg) || Double.isInfinite(rawDeg)) {
                        lastReadingValid = false;
                        return;
                    }
                    double raw = ((rawDeg % 360.0) + 360.0) % 360.0;
                    lastReadingValid = true;
                    if (!hasReading) {
                        lastRawDeg = raw;
                        hasReading = true;
                        return;
                    }
                    unwrappedEncoderDeg += TurretAim.normalizeDeg(raw - lastRawDeg);
                    lastRawDeg = raw;
                }

                /**
                 * Declares that the turret is physically at knownTurretAngleDeg right now.
                 * Called by the OpMode (on INIT or a button), never automatically.
                 * @throws IllegalStateException if no valid reading has been received yet
                 * @throws IllegalArgumentException if the angle is NaN or infinite
                 */
                public void setHome(double knownTurretAngleDeg) {
                    if (!hasReading) {
                        throw new IllegalStateException("Cannot home before the first valid encoder reading");
                    }
                    if (Double.isNaN(knownTurretAngleDeg) || Double.isInfinite(knownTurretAngleDeg)) {
                        throw new IllegalArgumentException("home angle must be finite, got " + knownTurretAngleDeg);
                    }
                    offsetDeg = knownTurretAngleDeg - rawTurretDeg();
                    homed = true;
                }

                /**
                 * Saves the current turret angle and last raw reading, or {@link Snapshot#NONE} if not homed.
                 */
                public Snapshot snapshot() {
                    if (!homed) return Snapshot.NONE;
                    return new Snapshot(true, getTurretAngleDeg(), lastRawDeg);
                }

                /**
                 * Restores the homed state from a snapshot taken earlier (e.g. at the end of AUTO),
                 * but only if the encoder hasn't moved more than toleranceDeg (ENCODER degrees,
                 * shortest path) since then. The small change found is applied to the angle.
                 *
                 * Returns false and leaves this tracker completely unchanged if: snap is null/NONE,
                 * currentRawDeg is NaN/infinite, toleranceDeg is NaN/negative/>= 180, or the raw
                 * reading moved more than toleranceDeg.
                 *
                 * Limitation: a move of a whole encoder turn (57.6 turret deg at 6.25:1, or any
                 * multiple) gives the same raw reading and cannot be detected.
                 *
                 * @param toleranceDeg no default; UNVERIFIED for V2
                 */
                public boolean restoreFrom(Snapshot snap, double currentRawDeg, double toleranceDeg) {
                    if (snap == null || !snap.isPresent()) return false;
                    if (Double.isNaN(currentRawDeg) || Double.isInfinite(currentRawDeg)) return false;
                    if (Double.isNaN(toleranceDeg) || toleranceDeg < 0 || toleranceDeg >= 180) return false;

                    double raw = ((currentRawDeg % 360.0) + 360.0) % 360.0;
                    double delta = TurretAim.normalizeDeg(raw - snap.rawDeg());
                    if (Math.abs(delta) > toleranceDeg) return false;

                    hasReading = true;
                    lastReadingValid = true;
                    lastRawDeg = raw;
                    unwrappedEncoderDeg = 0;
                    offsetDeg = snap.turretAngleDeg() + sign * delta / ratio;
                    homed = true;
                    return true;
                }

                /** True once the tracker has been homed. */
                public boolean isHomed() { return homed; }

                /** Turret angle in degrees, or NaN if not homed. */
                public double getTurretAngleDeg() {
                    return homed ? rawTurretDeg() + offsetDeg : Double.NaN;
                }

                /** False if the most recent update() got a NaN/infinite reading. */
                public boolean lastReadingValid() { return lastReadingValid; }

                /** Total encoder motion counted since the first reading, degrees (for telemetry/debug). */
                public double getUnwrappedEncoderDeg() { return unwrappedEncoderDeg; }

                /** Gear ratio passed to the constructor. */
                public double getRatio() { return ratio; }

                /** Direction sign passed to the constructor. */
                public int getSign() { return sign; }

                /** Turret angle from the unwrapped encoder angle, before the home offset. */
                private double rawTurretDeg() {
                    return sign * unwrappedEncoderDeg / ratio;
                }
            }

            /**
             * PD controller for turret angle (Stage C, pure logic). NOT verified on the robot.
             * Gains have no defaults and are UNTUNED for V2.
             *
             * Sign convention: positive power must make the turret angle INCREASE (counter-clockwise).
             * The hardware wrapper is responsible for servo directions that make this true; if it is
             * wrong, the limit guard below protects the wrong side.
             *
             * No wrap-around: the error is a plain difference, so the turret always moves directly to
             * the clamped target and never takes a "shortcut" across the area outside its limits.
             */
            public static final class TurretController {

                private final double kP;
                private final double kD;
                private final double maxPower;

                private boolean hasLast = false;
                private double lastCurrentDeg = 0;

                /**
                 * @param kP proportional gain (power per degree), finite and >= 0. UNTUNED.
                 * @param kD derivative gain (power per degree/second), finite and >= 0. UNTUNED.
                 * @param maxPower output limit, 0 to 1. UNTUNED.
                 */
                public TurretController(double kP, double kD, double maxPower) {
                    if (!isFinite(kP) || kP < 0) throw new IllegalArgumentException("kP must be finite and >= 0");
                    if (!isFinite(kD) || kD < 0) throw new IllegalArgumentException("kD must be finite and >= 0");
                    if (!isFinite(maxPower) || maxPower < 0 || maxPower > 1) {
                        throw new IllegalArgumentException("maxPower must be between 0 and 1");
                    }
                    this.kP = kP;
                    this.kD = kD;
                    this.maxPower = maxPower;
                }

                /**
                 * @param homed      false = output 0 (angle unknown)
                 * @param currentDeg turret angle now (continuous degrees)
                 * @param targetDeg  desired turret angle; clamped into [minDeg, maxDeg]
                 * @param minDeg     lower software limit; NaN = unset = output 0
                 * @param maxDeg     upper software limit; NaN = unset = output 0
                 * @param dtSec      seconds since the previous call; D term is 0 if not > 0
                 * @return power in [-maxPower, maxPower]; positive = angle increases
                 */
                public double calculate(boolean homed, double currentDeg, double targetDeg,
                                        double minDeg, double maxDeg, double dtSec) {
                    if (!homed || !isFinite(currentDeg) || !isFinite(targetDeg)
                            || !isFinite(minDeg) || !isFinite(maxDeg) || minDeg > maxDeg) {
                        reset();
                        return 0.0;
                    }

                    double clampedTarget = Math.max(minDeg, Math.min(maxDeg, targetDeg));
                    double error = clampedTarget - currentDeg;

                    // Derivative on measurement: no jolt when the target jumps.
                    double rate = 0.0;
                    if (hasLast && isFinite(dtSec) && dtSec > 0) {
                        rate = (currentDeg - lastCurrentDeg) / dtSec;
                    }
                    lastCurrentDeg = currentDeg;
                    hasLast = true;

                    double power = kP * error - kD * rate;
                    power = Math.max(-maxPower, Math.min(maxPower, power));

                    // Never push further past a limit.
                    if (currentDeg >= maxDeg && power > 0) power = 0.0;
                    if (currentDeg <= minDeg && power < 0) power = 0.0;
                    return power;
                }

                /** Forget the previous angle (D term restarts at 0). */
                public void reset() {
                    hasLast = false;
                }

                /** Proportional gain. */
                public double getKP() { return kP; }
                /** Derivative gain. */
                public double getKD() { return kD; }
                /** Power limit. */
                public double getMaxPower() { return maxPower; }

                /** True if v is neither NaN nor infinite. */
                private static boolean isFinite(double v) {
                    return !Double.isNaN(v) && !Double.isInfinite(v);
                }
            }

            /**
             * Runaway / stale thresholds for the match-path turret loop (review Fix 3). Same meaning as the
             * tuning OpMode's: {@link TurretTuning.RunawayDetector} (opposite motion, error growing) and
             * {@link TurretTuning.StallDetector} (power but no motion). All UNVERIFIED; if any is NaN or
             * invalid, the loop refuses to move the turret (power 0, THRESHOLDS_UNSET).
             */
            public static final class GuardConfig {
                public static final GuardConfig UNSET = new GuardConfig(
                        Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);

                public final double oppositeDeg, errorGrowthDeg, stallSec, stallMinMoveDeg, stallMinPower;
                /**
                 * Settle exemption (review Run 4), turret degrees: while |angle - target| <= this, the stall
                 * check is suspended (a turret parked just short of the target, still pushed by the P term,
                 * is not a stale encoder). NaN = no exemption, the stall check applies everywhere.
                 */
                public final double settledDeadbandDeg;

                /** No settle exemption (settledDeadbandDeg NaN): the stall check applies everywhere. */
                public GuardConfig(double oppositeDeg, double errorGrowthDeg,
                                   double stallSec, double stallMinMoveDeg, double stallMinPower) {
                    this(oppositeDeg, errorGrowthDeg, stallSec, stallMinMoveDeg, stallMinPower, Double.NaN);
                }

                /** @param settledDeadbandDeg NaN (no exemption) or finite > 0 */
                public GuardConfig(double oppositeDeg, double errorGrowthDeg,
                                   double stallSec, double stallMinMoveDeg, double stallMinPower,
                                   double settledDeadbandDeg) {
                    this.oppositeDeg = oppositeDeg;
                    this.errorGrowthDeg = errorGrowthDeg;
                    this.stallSec = stallSec;
                    this.stallMinMoveDeg = stallMinMoveDeg;
                    this.stallMinPower = stallMinPower;
                    this.settledDeadbandDeg = settledDeadbandDeg;
                }

                /** True only if every threshold is set and valid. */
                public boolean isValid() {
                    return TurretTuning.RunawayDetector.thresholdsValid(oppositeDeg, errorGrowthDeg)
                            && TurretTuning.StallDetector.thresholdsValid(stallSec, stallMinMoveDeg, stallMinPower)
                            && (Double.isNaN(settledDeadbandDeg) // optional; a set value must be finite > 0
                                || (!Double.isInfinite(settledDeadbandDeg) && settledDeadbandDeg > 0));
                }

                /** True when the settle exemption is set and |angleDeg - targetDeg| is within it. */
                boolean isSettled(double angleDeg, double targetDeg) {
                    return !Double.isNaN(settledDeadbandDeg) && !Double.isNaN(angleDeg) && !Double.isNaN(targetDeg)
                            && Math.abs(angleDeg - targetDeg) <= settledDeadbandDeg;
                }
            }

            /** Safety status of a {@link TurretLoop} (review Fix 3). Anything but OK means power 0. */
            public enum GuardStatus {
                OK,
                /** A runaway / stale threshold is NaN or invalid: the turret refuses to move. */
                THRESHOLDS_UNSET,
                /** Latched: the angle moved against the power (wrong direction or sign). */
                RUNAWAY_OPPOSITE_MOTION,
                /** Latched: the error grew while pushing toward the target. */
                RUNAWAY_ERROR_GROWING,
                /** Latched: power applied but the angle did not move (stale / unplugged encoder, jam). */
                STALE_NO_MOTION,
                /** Latched: the encoder gave an invalid (NaN) reading while homed; the turn count can't be trusted. */
                STALE_ENCODER_INVALID
            }

            /**
             * One turret control loop (Stage C Part 2, pure logic). NOT verified on the robot.
             *
             * Each update(): read the raw encoder, update the tracker, compute power with the
             * controller, send it to the output. Nothing moves unless the turret is homed and the
             * limits and target are set (the controller returns 0 otherwise).
             *
             * Runaway / stale guard (review Fix 3): while homed, every update() first checks the reading
             * is valid, then runs the RunawayDetector and StallDetector with the power sent on the
             * previous loop. A trip sends power 0 and LATCHES (status shown by {@link #getGuardStatus()})
             * until a successful home() or restore(), or a new loop (OpMode restart). If the GuardConfig is
             * not valid (NaN thresholds, the default), the loop sends power 0 every time: THRESHOLDS_UNSET.
             * Within GuardConfig.settledDeadbandDeg of the (clamped) target the stall check is suspended and
             * its window restarts (review Run 4; NaN = no exemption). The runaway checks always run.
             *
             * Target and limits start as NaN (unset).
             */
            public static final class TurretLoop {

                private final RawAngleSource source;
                private final TurretEncoderTracker tracker;
                private final TurretController controller;
                private final PowerOutput output;
                private final GuardConfig guard;
                private final TurretTuning.RunawayDetector runaway = new TurretTuning.RunawayDetector();
                private final TurretTuning.StallDetector stall = new TurretTuning.StallDetector();

                private double targetDeg = Double.NaN;
                private double minDeg = Double.NaN;
                private double maxDeg = Double.NaN;
                private double lastPower = 0.0;
                private GuardStatus latched = GuardStatus.OK;

                /** No guard thresholds ({@link GuardConfig#UNSET}): the turret never moves (THRESHOLDS_UNSET). */
                public TurretLoop(RawAngleSource source, TurretEncoderTracker tracker,
                                  TurretController controller, PowerOutput output) {
                    this(source, tracker, controller, output, GuardConfig.UNSET);
                }

                /** @param guard runaway / stale thresholds; null = UNSET */
                public TurretLoop(RawAngleSource source, TurretEncoderTracker tracker,
                                  TurretController controller, PowerOutput output, GuardConfig guard) {
                    if (source == null || tracker == null || controller == null || output == null) {
                        throw new IllegalArgumentException("TurretLoop arguments must not be null");
                    }
                    this.source = source;
                    this.tracker = tracker;
                    this.controller = controller;
                    this.output = output;
                    this.guard = guard == null ? GuardConfig.UNSET : guard;
                }

                /** Desired turret angle (degrees, CCW positive, 0 = robot forward). NaN = no target. */
                public void setTargetDeg(double deg) { targetDeg = deg; }

                /** Software limits in turret degrees. NaN = unset (turret won't move). */
                public void setLimits(double minDeg, double maxDeg) {
                    this.minDeg = minDeg;
                    this.maxDeg = maxDeg;
                }

                /**
                 * Runs one loop: read, track, control, output. Call every loop.
                 * @param dtSec seconds since the previous call (D term is 0 if not > 0)
                 * @return the power sent
                 */
                public double update(double dtSec) {
                    tracker.update(source.readRawDegrees());
                    if (!guard.isValid()) return refuse();
                    if (latched == GuardStatus.OK && tracker.isHomed()) checkGuard(dtSec);
                    if (latched != GuardStatus.OK) return refuse();
                    double power = controller.calculate(tracker.isHomed(), tracker.getTurretAngleDeg(),
                            targetDeg, minDeg, maxDeg, dtSec);
                    send(power);
                    return power;
                }

                /** Runs the stale and runaway checks with the power sent on the previous loop; latches a trip. */
                private void checkGuard(double dtSec) {
                    if (!tracker.lastReadingValid()) {
                        latched = GuardStatus.STALE_ENCODER_INVALID;
                        return;
                    }
                    double angle = tracker.getTurretAngleDeg();
                    if (runaway.update(angle, clampedTarget(), lastPower, guard.oppositeDeg, guard.errorGrowthDeg)) {
                        latched = runaway.getReason() == TurretTuning.RunawayDetector.Reason.OPPOSITE_MOTION
                                ? GuardStatus.RUNAWAY_OPPOSITE_MOTION : GuardStatus.RUNAWAY_ERROR_GROWING;
                        return;
                    }
                    if (guard.isSettled(angle, clampedTarget())) {
                        // Settle exemption (review Run 4): parked within the deadband of the target, still
                        // pushed by the P term. No stall check, and the window restarts so pushing time from
                        // before the deadband never counts after leaving it. Runaway checks still ran above.
                        stall.reset(); // not tripped here (latched would be set), so this only clears the window
                        return;
                    }
                    if (stall.update(angle, lastPower, dtSec, guard.stallSec, guard.stallMinMoveDeg, guard.stallMinPower)) {
                        latched = GuardStatus.STALE_NO_MOTION;
                    }
                }

                /** The target the controller actually pushes toward (clamped into the limits), or NaN. */
                private double clampedTarget() {
                    if (!isFiniteD(targetDeg) || !isFiniteD(minDeg) || !isFiniteD(maxDeg) || minDeg > maxDeg) {
                        return Double.NaN;
                    }
                    return Math.max(minDeg, Math.min(maxDeg, targetDeg));
                }

                /** Refuses to drive: resets the controller, sends 0 power and returns 0. */
                private double refuse() {
                    controller.reset();
                    send(0.0);
                    return 0.0;
                }

                /** Clears the latched guard and resets the runaway and stall detectors. */
                private void clearGuard() {
                    latched = GuardStatus.OK;
                    runaway.reset();
                    stall.reset();
                }

                /** OK, THRESHOLDS_UNSET (guard config not valid), or the latched trip. */
                public GuardStatus getGuardStatus() {
                    if (!guard.isValid()) return GuardStatus.THRESHOLDS_UNSET;
                    return latched;
                }

                /** The runaway / stale guard settings. */
                public GuardConfig getGuardConfig() { return guard; }

                /** True if v is neither NaN nor infinite. */
                private static boolean isFiniteD(double v) {
                    return !Double.isNaN(v) && !Double.isInfinite(v);
                }

                /**
                 * Reads the raw encoder and updates the tracker only. No controller call, no output call,
                 * so it is safe in init_loop (G403). Does not home by itself.
                 */
                public void observe() {
                    tracker.update(source.readRawDegrees());
                }

                /** Sends 0 power and clears the controller's D memory. */
                public void stop() {
                    controller.reset();
                    send(0.0);
                }

                /**
                 * Homes the turret at knownDeg using a fresh encoder reading.
                 * The turret must physically be at knownDeg. Called by the OpMode, never automatically.
                 * A successful home also clears a latched runaway / stale trip (review Fix 3).
                 * @return false (and stays as before, trip included) if the fresh reading is NaN/invalid
                 */
                public boolean home(double knownDeg) {
                    tracker.update(source.readRawDegrees());
                    if (!tracker.lastReadingValid()) return false;
                    tracker.setHome(knownDeg);
                    controller.reset();
                    clearGuard();
                    return true;
                }

                /** See {@link TurretEncoderTracker#snapshot()}. */
                public TurretEncoderTracker.Snapshot snapshot() {
                    return tracker.snapshot();
                }

                /**
                 * Restores the homed state from a snapshot using a fresh encoder reading.
                 * See {@link TurretEncoderTracker#restoreFrom}. toleranceDeg is in encoder degrees, UNVERIFIED.
                 * A successful restore counts as a re-home and clears a latched trip (review Fix 3).
                 */
                public boolean restore(TurretEncoderTracker.Snapshot snap, double toleranceDeg) {
                    boolean ok = tracker.restoreFrom(snap, source.readRawDegrees(), toleranceDeg);
                    if (ok) {
                        controller.reset();
                        clearGuard();
                    }
                    return ok;
                }

                /** True once the tracker has been homed. */
                public boolean isHomed() { return tracker.isHomed(); }

                /** Turret angle in degrees, or NaN if not homed. */
                public double getAngleDeg() { return tracker.getTurretAngleDeg(); }

                /** Current target angle, degrees. */
                public double getTargetDeg() { return targetDeg; }
                /** Lower soft limit, degrees. */
                public double getMinDeg() { return minDeg; }
                /** Upper soft limit, degrees. */
                public double getMaxDeg() { return maxDeg; }

                /** The last power sent to the output. */
                public double getLastPower() { return lastPower; }

                /** Sends a power to the output and remembers it as the last power. */
                private void send(double power) {
                    lastPower = power;
                    output.setPower(power);
                }
            }
        }

        // ════════════════════════════════════════════════════════════════════════
        // TURRET TUNING   (was Utils/TurretTuning.java)
        // ════════════════════════════════════════════════════════════════════════

        /**
         * V2 turret tuning logic (Stage G), used by tuning/V2TurretTuning. Pure logic, no hardware,
         * unit-tested on a PC. NOT verified on the robot.
         *
         * Sign convention (same as TurretControl): turret angle in degrees, counter-clockwise positive
         * AS SEEN FROM ABOVE, and positive power must make the angle increase. Only LimitGuard.guard()
         * relies on that sign; the direction tests never do (they abort on the measured angle alone).
         *
         * Every setting is passed in; NaN / invalid settings mean "output 0" (never a guessed default).
         */
        public static final class TurretTuning {

            /** Not instantiable: static members only. */
            private TurretTuning() {}

            /** True if v is neither NaN nor infinite. */
            public static boolean finite(double v) {
                return !Double.isNaN(v) && !Double.isInfinite(v);
            }

            /** True if v is finite and > 0. */
            static boolean positive(double v) {
                return finite(v) && v > 0;
            }

            // ─────────────────────────────────────────────────────────────────────────

            /**
             * Safe software limits from the two hand-recorded limit angles, shrunk by a margin.
             * UNSET (NaN) if either limit is missing, the margin is not > 0, or nothing is left.
             */
            public static final class LimitGuard {

                public static final LimitGuard UNSET = new LimitGuard(Double.NaN, Double.NaN);

                private final double safeMin;
                private final double safeMax;

                /** Builds a guard from the safe minimum and maximum angles. */
                private LimitGuard(double safeMin, double safeMax) {
                    this.safeMin = safeMin;
                    this.safeMax = safeMax;
                }

                /**
                 * @param limitA one recorded limit angle (either side; order does not matter)
                 * @param limitB the other recorded limit angle
                 * @param marginDeg distance kept from each recorded limit, degrees, must be > 0
                 */
                public static LimitGuard of(double limitA, double limitB, double marginDeg) {
                    if (!finite(limitA) || !finite(limitB) || !positive(marginDeg)) return UNSET;
                    double lo = Math.min(limitA, limitB) + marginDeg;
                    double hi = Math.max(limitA, limitB) - marginDeg;
                    if (!(lo < hi)) return UNSET;
                    return new LimitGuard(lo, hi);
                }

                /** True if both safe limits are set. */
                public boolean isSet() { return finite(safeMin) && finite(safeMax); }

                /** Lower safe limit, NaN if unset. */
                public double safeMin() { return safeMin; }

                /** Upper safe limit, NaN if unset. */
                public double safeMax() { return safeMax; }

                /** True if set, angle finite, and safeMin <= angle <= safeMax (outside the margin of BOTH limits). */
                public boolean inside(double angleDeg) {
                    return isSet() && finite(angleDeg) && angleDeg >= safeMin && angleDeg <= safeMax;
                }

                /**
                 * True if the angle is outside the safe range, or within warnMarginDeg of either safe limit.
                 * False if unset or the angle is NaN (nothing to compare). An invalid warn margin only
                 * disables the "close to" part.
                 */
                public boolean nearLimit(double angleDeg, double warnMarginDeg) {
                    if (!isSet() || !finite(angleDeg)) return false;
                    if (!inside(angleDeg)) return true;
                    if (!finite(warnMarginDeg) || warnMarginDeg < 0) return false;
                    return angleDeg - safeMin <= warnMarginDeg || safeMax - angleDeg <= warnMarginDeg;
                }

                /**
                 * 0 if unset, angle or power NaN, or the power pushes further past a safe limit
                 * (positive power at/above safeMax, negative at/below safeMin). Otherwise the power.
                 * Relies on the sign convention, so only use it once the direction test has passed.
                 */
                public double guard(double angleDeg, double power) {
                    if (!isSet() || !finite(angleDeg) || !finite(power)) return 0.0;
                    if (angleDeg >= safeMax && power > 0) return 0.0;
                    if (angleDeg <= safeMin && power < 0) return 0.0;
                    return power;
                }

                /** Target clamped into [safeMin, safeMax], or NaN if unset / target NaN. */
                public double clampTarget(double targetDeg) {
                    if (!isSet() || !finite(targetDeg)) return Double.NaN;
                    return Math.max(safeMin, Math.min(safeMax, targetDeg));
                }

                /**
                 * LEFT (CCW from above) should be the LARGER angle. True if both are recorded and
                 * left < right, which suggests ENCODER_SIGN is wrong.
                 */
                public static boolean leftBelowRight(double leftDeg, double rightDeg) {
                    return finite(leftDeg) && finite(rightDeg) && leftDeg < rightDeg;
                }
            }

            // ─────────────────────────────────────────────────────────────────────────

            /**
             * Stick → jog power with a slow ramp up. Power DROPS instantly (to a smaller value, to 0, or
             * through 0 on reversal) and only RISES at rampPerSec. Invalid settings = 0.
             */
            public static final class JogRamp {

                private double current = 0.0;

                /** maxJogPower in (0, 1], rampPerSec > 0, deadband in [0, 1). */
                public static boolean settingsValid(double maxJogPower, double rampPerSec, double deadband) {
                    return positive(maxJogPower) && maxJogPower <= 1
                            && positive(rampPerSec)
                            && finite(deadband) && deadband >= 0 && deadband < 1;
                }

                /**
                 * @param stick -1..1 (clamped); |stick| <= deadband = 0
                 * @param dtSec seconds since the last call; no rise if not > 0
                 * @return power to send before limit guarding
                 */
                public double update(double stick, double maxJogPower, double rampPerSec,
                                     double deadband, double dtSec) {
                    if (!finite(stick) || !settingsValid(maxJogPower, rampPerSec, deadband)) {
                        current = 0.0;
                        return 0.0;
                    }
                    double s = Math.max(-1.0, Math.min(1.0, stick));
                    double target = Math.abs(s) <= deadband ? 0.0 : s * maxJogPower;

                    if (target == 0.0 || current * target < 0) current = 0.0;      // release / reversal
                    if (Math.abs(target) < Math.abs(current)) {                      // instant decrease
                        current = target;
                        return current;
                    }
                    double step = (finite(dtSec) && dtSec > 0) ? rampPerSec * dtSec : 0.0;
                    double diff = target - current;
                    current += Math.max(-step, Math.min(step, diff));
                    return current;
                }

                /** Sets the ramped power back to 0. */
                public void reset() { current = 0.0; }

                /** Current ramped power. */
                public double getCurrent() { return current; }
            }

            // ─────────────────────────────────────────────────────────────────────────

            /**
             * Runaway cutoff for powered modes (JOG, GAINS). Latches until reset().
             *
             * OPPOSITE_MOTION: while the power keeps the same sign, net angle motion AGAINST that sign
             * adds up; trips when it exceeds oppositeDeg.
             * ERROR_GROWING: while the power pushes toward the target, |error| rises more than
             * errorGrowthDeg above its smallest value since that push began (restarts on a new target).
             *
             * Both also catch a big overshoot coast, so thresholds must be larger than normal overshoot.
             * Thresholds are NaN placeholders; with NaN nothing trips, so the OpMode refuses power
             * unless {@link #thresholdsValid} is true.
             */
            public static final class RunawayDetector {

                /** Why the runaway detector tripped (NONE while it has not). */
                public enum Reason { NONE, OPPOSITE_MOTION, ERROR_GROWING }

                private Reason reason = Reason.NONE;
                private double prevAngle = Double.NaN;
                private int prevSign = 0;
                private double opposite = 0.0;
                private boolean tracking = false;
                private double minAbsError = Double.NaN;
                private double lastTarget = Double.NaN;

                /** True if both runaway thresholds are finite and > 0. */
                public static boolean thresholdsValid(double oppositeDeg, double errorGrowthDeg) {
                    return positive(oppositeDeg) && positive(errorGrowthDeg);
                }

                /**
                 * Call once per loop with the power sent on the PREVIOUS loop (what caused the motion
                 * just measured).
                 * @param targetDeg NaN = no target (jog: only the opposite-motion check runs)
                 * @return true if tripped (now or earlier)
                 */
                public boolean update(double angleDeg, double targetDeg, double powerSentLastLoop,
                                      double oppositeDeg, double errorGrowthDeg) {
                    if (reason != Reason.NONE) return true;
                    if (!finite(angleDeg)) {
                        prevAngle = Double.NaN;
                        prevSign = 0;
                        opposite = 0.0;
                        tracking = false;
                        lastTarget = targetDeg;
                        return false;
                    }
                    int sign = (finite(powerSentLastLoop) && powerSentLastLoop != 0)
                            ? (powerSentLastLoop > 0 ? 1 : -1) : 0;

                    // Opposite motion
                    if (sign == 0) {
                        opposite = 0.0;
                    } else {
                        if (sign != prevSign) opposite = 0.0;
                        if (finite(prevAngle)) {
                            opposite = Math.max(0.0, opposite - sign * (angleDeg - prevAngle));
                            if (opposite > oppositeDeg) reason = Reason.OPPOSITE_MOTION;
                        }
                    }
                    prevSign = sign;
                    prevAngle = angleDeg;

                    // Error growing while pushing toward the target
                    boolean sameTarget = finite(targetDeg) && targetDeg == lastTarget;
                    if (!sameTarget) tracking = false;
                    lastTarget = targetDeg;
                    double error = finite(targetDeg) ? targetDeg - angleDeg : Double.NaN;
                    if (finite(error) && sign != 0 && sign * error > 0) {
                        double a = Math.abs(error);
                        if (!tracking) {
                            tracking = true;
                            minAbsError = a;
                        } else {
                            minAbsError = Math.min(minAbsError, a);
                            if (a - minAbsError > errorGrowthDeg && reason == Reason.NONE) {
                                reason = Reason.ERROR_GROWING;
                            }
                        }
                    } else {
                        tracking = false;
                    }
                    return reason != Reason.NONE;
                }

                /** Clears the trip and all tracking state. */
                public void reset() {
                    reason = Reason.NONE;
                    prevAngle = Double.NaN;
                    prevSign = 0;
                    opposite = 0.0;
                    tracking = false;
                    minAbsError = Double.NaN;
                    lastTarget = Double.NaN;
                }

                /** True once the runaway detector has tripped. */
                public boolean isTripped() { return reason != Reason.NONE; }

                /** Why it tripped (NONE if it has not). */
                public Reason getReason() { return reason; }

                /** Net opposite motion counted so far (degrees), for telemetry. */
                public double getOppositeDeg() { return opposite; }
            }

            /**
             * "Power but no motion" cutoff (review Fix 3), next to {@link RunawayDetector}, which has no such
             * check. Catches a stale or unplugged encoder (an unplugged analog encoder reads a constant
             * voltage, so the angle stops changing) and a jammed turret pushing into something.
             *
             * While |power sent last loop| >= minPower with the same sign, the angle must move at least
             * minMoveDeg (from where that push began) within stallSec; otherwise it trips STALE and latches
             * until reset(). Moving minMoveDeg restarts the window. Power below minPower (e.g. the small
             * output near the target that can't overcome friction), a sign change, or an unknown angle
             * restarts the window and never counts.
             *
             * Thresholds are NaN placeholders (UNVERIFIED); with NaN nothing trips, so the caller must refuse
             * power unless {@link #thresholdsValid} is true.
             */
            public static final class StallDetector {

                private boolean tripped = false;
                private double startAngle = Double.NaN;
                private double elapsedSec = 0.0;
                private int pushSign = 0;

                /** stallSec > 0, minMoveDeg > 0, 0 < minPower <= 1. */
                public static boolean thresholdsValid(double stallSec, double minMoveDeg, double minPower) {
                    return positive(stallSec) && positive(minMoveDeg) && positive(minPower) && minPower <= 1.0;
                }

                /**
                 * Call once per loop with the power sent on the PREVIOUS loop and the time since then.
                 * @return true if tripped (now or earlier)
                 */
                public boolean update(double angleDeg, double powerSentLastLoop, double dtSec,
                                      double stallSec, double minMoveDeg, double minPower) {
                    if (tripped) return true;
                    int sign = (finite(powerSentLastLoop) && finite(minPower) && Math.abs(powerSentLastLoop) >= minPower)
                            ? (powerSentLastLoop > 0 ? 1 : -1) : 0;
                    if (!finite(angleDeg) || sign == 0 || sign != pushSign || !finite(startAngle)) {
                        // Not pushing (or a new push): start a fresh window here.
                        pushSign = finite(angleDeg) ? sign : 0;
                        startAngle = finite(angleDeg) ? angleDeg : Double.NaN;
                        elapsedSec = 0.0;
                        return false;
                    }
                    if (finite(dtSec) && dtSec > 0) elapsedSec += dtSec;
                    if (Math.abs(angleDeg - startAngle) >= minMoveDeg) {
                        startAngle = angleDeg;
                        elapsedSec = 0.0;
                        return false;
                    }
                    if (elapsedSec >= stallSec) tripped = true;
                    return tripped;
                }

                /** Clears the trip and the stall timer. */
                public void reset() {
                    tripped = false;
                    startAngle = Double.NaN;
                    elapsedSec = 0.0;
                    pushSign = 0;
                }

                /** True once the stall detector has tripped. */
                public boolean isTripped() { return tripped; }

                /** Seconds pushed in the current window without moving minMoveDeg, for telemetry. */
                public double getElapsedSec() { return elapsedSec; }
            }

            // ─────────────────────────────────────────────────────────────────────────

            /** Direction-test result: not run, running, a measurement, or why it aborted. */
            public enum Result {
                NOT_RUN, RUNNING, INCREASED, DECREASED, NO_MOVEMENT,
                ABORTED_NEAR_LIMIT, ABORTED_ANGLE_LOST, ABORTED_BY_USER, INVALID_SETTINGS;

                /** True for a finished measurement (INCREASED / DECREASED / NO_MOVEMENT). */
                public boolean isMeasurement() {
                    return this == INCREASED || this == DECREASED || this == NO_MOVEMENT;
                }
            }

            /**
             * One direction test: apply a small positive power and see whether the measured angle
             * increased. Stops on time, on travel, or ABORTS as soon as the measured angle leaves the
             * guard's safe range on EITHER side (never assumes which way the power moves it).
             */
            public static final class DirectionTest {

                private Result result = Result.NOT_RUN;
                private LimitGuard guard = LimitGuard.UNSET;
                private double power, durationSec, maxTravelDeg, minMoveDeg;
                private double startAngle = Double.NaN;
                private double elapsed = 0.0;
                private double moved = 0.0;

                /**
                 * @param power test power, (0, 1]
                 * @param durationSec stop after this long, > 0
                 * @param maxTravelDeg stop after moving this far either way, > 0
                 * @param minMoveDeg smaller movement = NO_MOVEMENT, > 0 and < maxTravelDeg
                 * @return RUNNING, or why it did not start (INVALID_SETTINGS, ABORTED_ANGLE_LOST, ABORTED_NEAR_LIMIT)
                 */
                public Result start(double angleDeg, LimitGuard guard, double power, double durationSec,
                                    double maxTravelDeg, double minMoveDeg) {
                    elapsed = 0.0;
                    moved = 0.0;
                    startAngle = Double.NaN;
                    if (guard == null || !guard.isSet() || !positive(power) || power > 1
                            || !positive(durationSec) || !positive(maxTravelDeg)
                            || !positive(minMoveDeg) || minMoveDeg >= maxTravelDeg) {
                        result = Result.INVALID_SETTINGS;
                        return result;
                    }
                    if (!finite(angleDeg)) {
                        result = Result.ABORTED_ANGLE_LOST;
                        return result;
                    }
                    if (!guard.inside(angleDeg)) {
                        result = Result.ABORTED_NEAR_LIMIT;
                        return result;
                    }
                    this.guard = guard;
                    this.power = power;
                    this.durationSec = durationSec;
                    this.maxTravelDeg = maxTravelDeg;
                    this.minMoveDeg = minMoveDeg;
                    this.startAngle = angleDeg;
                    result = Result.RUNNING;
                    return result;
                }

                /** Call every loop. @return the power to send now (0 unless RUNNING). */
                public double update(double angleDeg, double dtSec) {
                    if (result != Result.RUNNING) return 0.0;
                    if (!finite(angleDeg)) {
                        result = Result.ABORTED_ANGLE_LOST;
                        return 0.0;
                    }
                    moved = angleDeg - startAngle;
                    if (!guard.inside(angleDeg)) {
                        result = Result.ABORTED_NEAR_LIMIT;
                        return 0.0;
                    }
                    if (finite(dtSec) && dtSec > 0) elapsed += dtSec;
                    if (Math.abs(moved) >= maxTravelDeg || elapsed >= durationSec) {
                        result = classify(moved, minMoveDeg);
                        return 0.0;
                    }
                    return power;
                }

                /** Stops a running test (ABORTED_BY_USER). No effect otherwise. */
                public void abort() {
                    if (result == Result.RUNNING) result = Result.ABORTED_BY_USER;
                }

                /** Classifies a measured move: INCREASED, DECREASED or NO_MOVEMENT. */
                public static Result classify(double movedDeg, double minMoveDeg) {
                    if (!finite(movedDeg) || !positive(minMoveDeg)) return Result.NO_MOVEMENT;
                    if (movedDeg >= minMoveDeg) return Result.INCREASED;
                    if (movedDeg <= -minMoveDeg) return Result.DECREASED;
                    return Result.NO_MOVEMENT;
                }

                /** Current direction-test result. */
                public Result getResult() { return result; }
                /** True while the test is running. */
                public boolean isRunning() { return result == Result.RUNNING; }
                /** Angle moved since the test started, degrees. */
                public double getMovedDeg() { return moved; }
                /** Time since the test started, seconds. */
                public double getElapsedSec() { return elapsed; }
            }

            /**
             * Direction results for this session: the all-servo test (every servo at once, however many are fitted) and one per servo.
             * Powered modes are allowed only when {@link #allPassed()}.
             */
            public static final class DirectionStatus {

                private Result all = Result.NOT_RUN;
                private final Result[] servo;

                /** Creates the status for servoCount servos, every result NOT_RUN. */
                public DirectionStatus(int servoCount) {
                    if (servoCount <= 0) throw new IllegalArgumentException("servoCount must be > 0");
                    servo = new Result[servoCount];
                    Arrays.fill(servo, Result.NOT_RUN);
                }

                /** Records an all-servo measurement and clears the per-servo results. Non-measurements are ignored. */
                public void recordAll(Result r) {
                    if (r == null || !r.isMeasurement()) return;
                    all = r;
                    Arrays.fill(servo, Result.NOT_RUN);
                }

                /** Per-servo test is allowed only after the all-servo test INCREASED. */
                public boolean canTestServo() { return all == Result.INCREASED; }

                /** @return false (nothing recorded) if not allowed, index out of range, or not a measurement */
                public boolean recordServo(int index, Result r) {
                    if (!canTestServo() || index < 0 || index >= servo.length) return false;
                    if (r == null || !r.isMeasurement()) return false;
                    servo[index] = r;
                    return true;
                }

                /** All-servo test INCREASED and no single servo DECREASED. */
                public boolean allPassed() {
                    if (all != Result.INCREASED) return false;
                    for (Result r : servo) if (r == Result.DECREASED) return false;
                    return true;
                }

                /** Resets every result to NOT_RUN. */
                public void clear() {
                    all = Result.NOT_RUN;
                    Arrays.fill(servo, Result.NOT_RUN);
                }

                /** Result of the all-servos test. */
                public Result getAll() { return all; }
                /** Result for servo i. */
                public Result getServo(int i) { return servo[i]; }
                /** Number of servos. */
                public int servoCount() { return servo.length; }

                /**
                 * Suggested "is FORWARD" per servo from this session's results: all-servo DECREASED
                 * flips all; after an all-servo pass, each servo that DECREASED flips. Otherwise unchanged.
                 */
                public boolean[] suggestedForward(boolean[] currentForward) {
                    if (currentForward == null || currentForward.length != servo.length) {
                        throw new IllegalArgumentException("need one direction per servo");
                    }
                    boolean[] out = currentForward.clone();
                    if (all == Result.DECREASED) {
                        for (int i = 0; i < out.length; i++) out[i] = !out[i];
                    } else if (all == Result.INCREASED) {
                        for (int i = 0; i < out.length; i++) if (servo[i] == Result.DECREASED) out[i] = !out[i];
                    }
                    return out;
                }

                /** Advice text for the all-servos direction test. */
                public String adviceAll() {
                    switch (all) {
                        case INCREASED:
                            return "PASS: + power increases the angle. Now test each servo.";
                        case DECREASED:
                            return "FAIL: + power DECREASED the angle. If the hand-push check showed CCW (from above) "
                                    + "= angle increasing, flip ALL SERVO_DIRECTIONS; otherwise flip ENCODER_SIGN first and redo.";
                        case NO_MOVEMENT:
                            return "NO MOVEMENT: power too low, servo unplugged/unpowered, or servos fighting each other.";
                        default:
                            return "Not run yet.";
                    }
                }

                /** Advice text for one servo's direction test. */
                public String adviceServo(int i) {
                    switch (servo[i]) {
                        case INCREASED:
                            return "OK";
                        case DECREASED:
                            return "FLIP SERVO_DIRECTIONS[" + i + "] (it fights the others)";
                        case NO_MOVEMENT:
                            return "no movement alone: too weak alone, unplugged, or stalled; check by eye";
                        default:
                            return "not run";
                    }
                }
            }

            // ─────────────────────────────────────────────────────────────────────────

            /** Error and overshoot for one target step (GAINS mode). */
            public static final class StepResponse {

                private double start = Double.NaN;
                private double target = Double.NaN;
                private double error = Double.NaN;
                private double overshoot = Double.NaN;

                /** New step from startAngle to target. Overshoot is NaN if either is NaN or they are equal. */
                public void begin(double startAngleDeg, double targetDeg) {
                    start = startAngleDeg;
                    target = targetDeg;
                    error = (finite(start) && finite(target)) ? target - start : Double.NaN;
                    overshoot = (finite(start) && finite(target) && start != target) ? 0.0 : Double.NaN;
                }

                /** Updates the error (target - angle) and the largest overshoot; error is NaN when either is not finite. */
                public void update(double angleDeg) {
                    if (!finite(target) || !finite(angleDeg)) {
                        error = Double.NaN;
                        return;
                    }
                    error = target - angleDeg;
                    if (finite(overshoot)) {
                        double dir = Math.signum(target - start);
                        overshoot = Math.max(overshoot, -dir * error);
                    }
                }

                /** target - angle, degrees. */
                public double getErrorDeg() { return error; }

                /** Largest distance past the target in the direction of travel (>= 0), or NaN. */
                public double getOvershootDeg() { return overshoot; }

                /** Step target angle, degrees. */
                public double getTargetDeg() { return target; }
            }

            // ─────────────────────────────────────────────────────────────────────────

            /**
             * Measured encoder-to-turret ratio: |encoder degrees moved since homing| /
             * |protractor angle - home angle|. NaN if anything is NaN or the turret moved < 1 degree.
             */
            public static double measuredRatio(double encoderDegSinceHome, double protractorDeg, double homeDeg) {
                if (!finite(encoderDegSinceHome) || !finite(protractorDeg) || !finite(homeDeg)) return Double.NaN;
                double turretMoved = protractorDeg - homeDeg;
                if (Math.abs(turretMoved) < 1.0) return Double.NaN;
                return Math.abs(encoderDegSinceHome) / Math.abs(turretMoved);
            }

            /** value + dir * step, clamped to [min, max]. Unchanged if step is not > 0 or value is NaN. */
            public static double adjust(double value, double step, int dir, double min, double max) {
                if (!finite(value) || !positive(step) || dir == 0) return value;
                double v = value + Math.signum(dir) * step;
                v = Math.round(v * 1e9) / 1e9; // drop floating-point noise from repeated steps
                return Math.max(min, Math.min(max, v));
            }

            /**
             * A button that must be HELD for holdSec before it fires (once per hold). NaN / invalid
             * holdSec = never fires. Used for homing so it cannot happen by a stray tap.
             */
            public static final class HoldButton {

                private double heldSec = 0.0;
                private boolean fired = false;

                /** Returns true once when the button has been held for holdSec; resets when released. */
                public boolean update(boolean pressed, double dtSec, double holdSec) {
                    if (!pressed) {
                        heldSec = 0.0;
                        fired = false;
                        return false;
                    }
                    if (fired) return false;
                    if (finite(dtSec) && dtSec > 0) heldSec += dtSec;
                    if (positive(holdSec) && heldSec >= holdSec) {
                        fired = true;
                        return true;
                    }
                    return false;
                }

                /** How long the button has been held, seconds. */
                public double getHeldSec() { return heldSec; }
            }

            // ─────────────────────────────────────────────────────────────────────────

            /** Java number for a paste line: "Double.NaN" for NaN/infinite, else up to 6 decimals. */
            public static String javaNumber(double v) {
                if (!finite(v)) return "Double.NaN";
                String s = String.format(Locale.US, "%.6f", v);
                if (Double.parseDouble(s) == 0.0) return "0.0";
                s = s.replaceAll("0+$", "");
                if (s.endsWith(".")) s += "0";
                return s;
            }

            /** Lines to paste into TurretSystem.TurretHardware.TurretServos and TurretSystem.TurretLogic.TurretControl.TurretEncoderTracker. */
            public static List<String> pasteLines(double minDeg, double maxDeg, double homeDeg, int encoderSign,
                                                  boolean[] servoForward, double kP, double kD, double maxPower) {
                List<String> out = new ArrayList<>();
                out.add("// robot/TurretHardware.java, TurretServos:");
                out.add("public static final double MIN_DEG = " + javaNumber(minDeg) + ";");
                out.add("public static final double MAX_DEG = " + javaNumber(maxDeg) + ";");
                out.add("public static final int ENCODER_SIGN = " + encoderSign + ";");
                StringBuilder dirs = new StringBuilder("public static final DcMotorSimple.Direction[] SERVO_DIRECTIONS = { ");
                for (int i = 0; i < servoForward.length; i++) {
                    if (i > 0) dirs.append(", ");
                    dirs.append(servoForward[i] ? "DcMotorSimple.Direction.FORWARD" : "DcMotorSimple.Direction.REVERSE");
                }
                dirs.append(" };");
                out.add(dirs.toString());
                out.add(gainLine("KP", kP));
                out.add(gainLine("KD", kD));
                out.add(gainLine("MAX_POWER", maxPower));
                out.add("// Utils/TurretLogic.java, TurretControl.TurretEncoderTracker:");
                out.add("public static final double HOME_ANGLE_DEG = " + javaNumber(homeDeg) + ";");
                return out;
            }

            /**
             * A gain never prints NaN (review Run 4): TurretController throws on a NaN gain, so a pasted
             * "KD = Double.NaN" would disable the turret. An untuned (non-finite) gain prints a comment.
             * Limits and thresholds still print Double.NaN (NaN = unset is their safe meaning).
             */
            private static String gainLine(String name, double v) {
                if (!finite(v)) return "// " + name + ": not tuned, leave the current value";
                return "public static final double " + name + " = " + javaNumber(v) + ";";
            }
        }
    }

    // ════════════════════════════════════════════════════════════════════════
    // SECTION: HARDWARE
    // Hardware wrappers: these talk to the SDK. Compiles; NOT verified on the robot.
    // ════════════════════════════════════════════════════════════════════════

    // ────────────────────────────────────────────────────────────────────────
    // TURRET HARDWARE   (was robot/TurretHardware.java)
    // ────────────────────────────────────────────────────────────────────────

    /**
     * V2 turret hardware: 2 Axon servos in continuous-rotation mode (CRServo) + absolute encoder.
     * Compiles; NOT verified on hardware. (Was 3 servos; the super servos did not arrive, 12/2026.)
     *
     * Merged file (no behavior change): TurretServos and AnalogTurretEncoder (Stage C Part 2),
     * each kept unchanged as a static nested class.
     */
    public static final class TurretHardware {

        /** Not instantiable: a holder for the nested classes below. */
        private TurretHardware() {}

        /**
         * V2 turret hardware (Stage C Part 2): continuous-rotation servos (now 2 Axons in CR mode,
         * one per SERVO_NAMES entry) driven with the SAME power, plus an absolute encoder on a 100T:16T
         * pulley. Compiles; NOT verified on hardware. Nothing here assumes a servo count: every loop
         * runs over SERVO_NAMES, and the controller / guard work on the turret angle, not per servo.
         * Used by teleop/V2TeleOp.
         *
         * Safety:
         * - init() never sets any power (G403).
         * - init() always builds a fresh, UNHOMED turret. Homed state only carries over from AUTO
         *   through snapshot()/restore(), which checks the encoder hasn't moved.
         * - Limits are NaN and gains are 0 until measured/tuned, so the turret cannot move yet.
         * - Runaway / stale guard (review Fix 3) inside TurretLoop: power 0 and a latched status on
         *   motion against the power, a growing error, or power with no motion (stale / unplugged
         *   encoder). Cleared only by re-homing. While its thresholds are NaN the turret never moves.
         *
         * (Old robot, for reference only: a DC motor named "turret" and an analog encoder named
         * "turretEncoder". Not used here.)
         */
        public static final class TurretServos {

            // ── Hardware config (ALL UNVERIFIED placeholders; must match the V2 robot config) ──
            /** 2 Axon servos in continuous-rotation mode (turretServoC removed: super servos did not arrive). */
            public static final String[] SERVO_NAMES = { "turretServoA", "turretServoB" };
            public static final String ENCODER_NAME = "turretAbsEncoder";
            /**
             * One direction per servo, same order as SERVO_NAMES. Must make + power = turret angle increasing (CCW).
             * UNVERIFIED: two servos on one gear may need OPPOSITE directions (mirror-mounted); find each with
             * "Tune: V2 Turret" DIR TEST. Must have exactly one entry per SERVO_NAMES entry (unit-tested).
             */
            public static final DcMotorSimple.Direction[] SERVO_DIRECTIONS = {
                    DcMotorSimple.Direction.FORWARD,
                    DcMotorSimple.Direction.FORWARD
            };

            // ── Encoder (UNVERIFIED) ──
            public static final double RATIO = TurretEncoderTracker.DEFAULT_RATIO;
            public static final int ENCODER_SIGN = 1;

            // ── Software limits, turret degrees (UNVERIFIED; NaN = unset = turret will not move) ──
            public static final double MIN_DEG = Double.NaN;
            public static final double MAX_DEG = Double.NaN;

            // ── Turret pivot offset from the Pinpoint tracking point, inches (forward +, left +) ──
            // UNVERIFIED; NaN = unset. Shared by V2TeleOp (aiming + shot distance) and the shooter
            // tuning OpMode (Stage F5: moved here from V2TeleOp so both use the same value).
            public static final double PIVOT_FORWARD_IN = Double.NaN;
            public static final double PIVOT_LEFT_IN    = Double.NaN;

            // ── Controller gains (UNTUNED placeholders; 0 = no output even when homed) ──
            public static final double KP = 0.0;
            public static final double KD = 0.0;
            public static final double MAX_POWER = 0.0;

            // ── Runaway / stale guard (review Fix 3; ALL UNVERIFIED; any NaN = the turret refuses to move) ──
            // Find them with "Tune: V2 Turret" (RUNAWAY_OPPOSITE_DEG / RUNAWAY_ERROR_GROWTH_DEG there have the
            // same meaning). Each must exceed normal overshoot / coast; see tuning/README.md.
            /** Net motion against the power's direction that trips RUNAWAY, turret degrees. */
            public static final double RUNAWAY_OPPOSITE_DEG = Double.NaN;
            /** Error growth while pushing toward a fixed target that trips RUNAWAY, turret degrees. */
            public static final double RUNAWAY_ERROR_GROWTH_DEG = Double.NaN;
            /** Time pushing at >= STALL_MIN_POWER without moving STALL_MIN_MOVE_DEG that trips STALE, seconds. */
            public static final double STALL_SEC = Double.NaN;
            /** Motion that proves the turret responds, turret degrees. */
            public static final double STALL_MIN_MOVE_DEG = Double.NaN;
            /** Power at or above which the turret is expected to move (0..1]. Below it, no stall check. */
            public static final double STALL_MIN_POWER = Double.NaN;
            /**
             * Settle exemption (review Run 4), turret degrees: within this of the target the stall check
             * is suspended. NaN = no exemption (the stall check applies everywhere; the turret still moves).
             * Optional, UNVERIFIED.
             */
            public static final double SETTLED_DEADBAND_DEG = Double.NaN;

            public static final TurretServos INSTANCE = new TurretServos();
            /** Singleton constructor: use INSTANCE. */
            private TurretServos() {}

            private CRServo[] servos;
            private TurretLoop loop;
            private long lastNanos = 0;

            /**
             * Gets hardware and builds a fresh, unhomed turret loop. Sets NO power. The previous
             * OpMode's servos and loop are forgotten first, so if this throws part-way nothing is
             * commanded and there is no loop (review R12).
             */
            public void init(HardwareMap hardwareMap) {
                servos = null;
                loop = null;
                lastNanos = 0;
                if (SERVO_DIRECTIONS.length != SERVO_NAMES.length) {
                    throw new IllegalStateException("SERVO_DIRECTIONS needs one entry per SERVO_NAMES entry ("
                            + SERVO_NAMES.length + "), has " + SERVO_DIRECTIONS.length);
                }
                CRServo[] s = new CRServo[SERVO_NAMES.length];
                for (int i = 0; i < s.length; i++) {
                    s[i] = hardwareMap.get(CRServo.class, SERVO_NAMES[i]);
                    s[i].setDirection(SERVO_DIRECTIONS[i]); // configuration only, no motion
                }
                servos = s;

                // ASSUMES ANALOG encoder. To swap sensors, replace this line with another RawAngleSource.
                AnalogTurretEncoder encoder =
                        new AnalogTurretEncoder(hardwareMap.get(AnalogInput.class, ENCODER_NAME));

                loop = new TurretLoop(
                        encoder,
                        new TurretEncoderTracker(RATIO, ENCODER_SIGN),
                        new TurretController(KP, KD, MAX_POWER),
                        this::setAllServos,
                        new GuardConfig(RUNAWAY_OPPOSITE_DEG, RUNAWAY_ERROR_GROWTH_DEG,
                                STALL_SEC, STALL_MIN_MOVE_DEG, STALL_MIN_POWER,
                                SETTLED_DEADBAND_DEG)); // review Fix 3 + Run 4
                loop.setLimits(MIN_DEG, MAX_DEG);
                lastNanos = 0;
            }

            /** Call every loop. Measures dt itself (first call uses dt = 0). */
            public void periodic() {
                if (loop == null) return;
                long now = System.nanoTime();
                double dt = (lastNanos == 0) ? 0.0 : (now - lastNanos) / 1e9;
                lastNanos = now;
                loop.update(dt);
            }

            /** Reads the encoder and updates turn counting WITHOUT sending any power (safe in init_loop, G403). */
            public void observe() {
                if (loop != null) loop.observe();
            }

            /** Sends 0 power to every turret servo. */
            public void stop() {
                if (loop != null) loop.stop();
            }

            /** Turret must physically be at knownDeg. @return false if not initialized or the reading is invalid. */
            public boolean home(double knownDeg) {
                return loop != null && loop.home(knownDeg);
            }

            /** Target: sets the turret target angle in degrees. Ignored before init(). */
            public void setTargetDeg(double deg) {
                if (loop != null) loop.setTargetDeg(deg);
            }

            /** Homed: true once the control loop is homed (false before init()). */
            public boolean isHomed() {
                return loop != null && loop.isHomed();
            }

            /** Turret angle in degrees, or NaN if not initialized / not homed. */
            public double getAngleDeg() {
                return loop == null ? Double.NaN : loop.getAngleDeg();
            }

            /** Last power: the power last sent to the servos (0 before init()). */
            public double getLastPower() {
                return loop == null ? 0.0 : loop.getLastPower();
            }

            /** Runaway / stale guard status (review Fix 3); null if not initialized. */
            public GuardStatus getGuardStatus() {
                return loop == null ? null : loop.getGuardStatus();
            }

            /** Snapshot: the encoder tracker's latest snapshot (NONE before init()). */
            public TurretEncoderTracker.Snapshot snapshot() {
                return loop == null ? TurretEncoderTracker.Snapshot.NONE : loop.snapshot();
            }

            /** toleranceDeg is in encoder degrees, UNVERIFIED. @return false if not initialized or restore refused. */
            public boolean restore(TurretEncoderTracker.Snapshot snap, double toleranceDeg) {
                return loop != null && loop.restore(snap, toleranceDeg);
            }

            /** All servos: sends the same power to every turret servo. */
            private void setAllServos(double power) {
                for (CRServo s : servos) s.setPower(power);
            }
        }

        /**
         * ASSUMES ANALOG, UNVERIFIED: reads an analog absolute encoder as
         * voltage / max voltage * 360 degrees.
         *
         * The V2 turret encoder's sensor type is not confirmed. If it isn't analog, write
         * another RawAngleSource and change the one line in TurretServos.init() that creates this.
         */
        public static final class AnalogTurretEncoder implements RawAngleSource {

            private final AnalogInput input;

            /** Constructor: wraps an analog input; throws if it is null. */
            public AnalogTurretEncoder(AnalogInput input) {
                if (input == null) throw new IllegalArgumentException("input must not be null");
                this.input = input;
            }

            /** Raw encoder angle in degrees (0-360), or NaN if the max voltage is invalid. */
            @Override
            public double readRawDegrees() {
                return voltsToDegrees(input.getVoltage(), input.getMaxVoltage());
            }

            /** volts / maxVolts * 360. NaN if maxVolts is not a positive finite number, or volts is not finite. */
            public static double voltsToDegrees(double volts, double maxVolts) {
                if (Double.isNaN(maxVolts) || Double.isInfinite(maxVolts) || maxVolts <= 0) return Double.NaN;
                if (Double.isNaN(volts) || Double.isInfinite(volts)) return Double.NaN;
                return volts / maxVolts * 360.0;
            }
        }
    }
}
