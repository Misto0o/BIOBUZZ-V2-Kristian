package org.firstinspires.ftc.teamcode.Utils;

import org.firstinspires.ftc.teamcode.Utils.ShooterLogic.Interpolator;

// ════════════════════════════════════════════════════════════════════════
// SHOOTER TABLES (legacy, DECODE)
// Own file again (was nested in Utils/ShooterLogic.java during the Utils merge).
// Fills the legacy robot/Turret lookup tables. Every table is EMPTY: the old
// robot's points were removed and are to be re-collected for V2. Pure logic,
// no hardware imports. The Interpolator it fills stays in ShooterLogic.java.
// ════════════════════════════════════════════════════════════════════════

/**
 * ShooterTables V2 — High Hood Experiment
 * Hood pushed toward 1.0 based on field-testing showing better accuracy at higher hood positions.
 * RPM kept the same as V1 — adjust only if shots fall short.
 */
public class ShooterTables {

    // ────────────────────────────────────────────────────────────────────
    // BLUE ALLIANCE TABLES
    // ────────────────────────────────────────────────────────────────────

    // ── LOAD BLUE SHOOTER: blue flywheel points (empty) ──
    /** Loads the blue alliance flywheel points (empty: to be re-collected for V2). */
    public static void loadBlueShooter(Interpolator i) {
        // Points to be re-collected for V2.
    }

    // ── LOAD BLUE HOOD: blue hood points (empty) ──
    /** Loads the blue alliance hood points (empty: to be re-collected for V2). */
    public static void loadBlueHood(Interpolator i) {
        // Points to be re-collected for V2.
    }

    // ────────────────────────────────────────────────────────────────────
    // RED ALLIANCE TABLES
    // ────────────────────────────────────────────────────────────────────

    // ── LOAD RED SHOOTER: red flywheel points (empty) ──
    /** Loads the red alliance flywheel points (empty: to be re-collected for V2). */
    public static void loadRedShooter(Interpolator i) {
        // Points to be re-collected for V2.
    }

    // ── LOAD RED HOOD: red hood points (empty) ──
    /** Loads the red alliance hood points (empty: to be re-collected for V2). */
    public static void loadRedHood(Interpolator i) {
        // Points to be re-collected for V2.
    }
}
