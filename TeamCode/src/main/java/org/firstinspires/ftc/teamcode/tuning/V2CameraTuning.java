package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Vision.Vision.FloorVision;
import org.firstinspires.ftc.teamcode.Vision.Vision.ThriftyCam;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * TUNING ONLY. ThriftyCam POLLEN-by-brightness tuning. Camera ONLY: no drivetrain, no mechanism,
 * no actuator commands at all. Compiles; NOT verified on hardware. Uses FTC Dashboard (pit only).
 *
 * Runs in INIT and after Start. The Driver Station Camera Stream (three-dot menu, Camera Stream)
 * only works in INIT, so do the brightness tuning there. Live view is ON here (never in match code).
 *
 * Settings are re-read every loop. Area, circularity, size-by-row, persistence, exposure and gain
 * apply at once. Brightness, ROI, blur and morph sizes need the portal rebuilt: telemetry says
 * "REBUILD NEEDED", press Cross.
 *
 * Controls (gamepad 1, INIT or running):
 *   Cross     rebuild the camera with the current settings (closes and reopens it, takes a moment)
 *   Square    size calibration: record (y, radius) of the closest blob that passed area + circularity
 *   Triangle  fit radius = a + b*y from the samples, print paste lines, and use the fit (SIZE_A / SIZE_B)
 *   Share     clear the samples
 */
@TeleOp(name = "Tune: V2 Camera", group = "Tuning")
public class V2CameraTuning extends LinearOpMode {

    /** Dashboard-editable settings. The defaults are a tuning starting guess, NOT a measured value. */
    @Config("V2 Camera Tuning")
    public static class CameraTune {
        /** Y (brightness) window 0..255. Tuning starting guess, NOT a measured value. */
        public static double MIN_BRIGHTNESS = 170, MAX_BRIGHTNESS = 255;
        /** Contour area window, px at 640x480. Tuning starting guess, NOT a measured value. */
        public static double MIN_AREA = 120, MAX_AREA = 30000;
        /** Minimum circularity 0..1. Tuning starting guess, NOT a measured value. */
        public static double MIN_CIRCULARITY = 0.60;
        /** ROI in pixels. Any NaN = whole frame. */
        public static double ROI_LEFT = Double.NaN, ROI_TOP = Double.NaN, ROI_RIGHT = Double.NaN, ROI_BOTTOM = Double.NaN;
        /** Manual exposure (ms) and gain. NaN = camera auto (not touched). */
        public static double EXPOSURE_MS = Double.NaN, GAIN = Double.NaN;
        /** Size-by-row model radius = SIZE_A + SIZE_B * y. NaN = not calibrated (Triangle fills them in). */
        public static double SIZE_A = Double.NaN, SIZE_B = Double.NaN;
        /** Relative radius tolerance (0.2 = 20%). NaN = size filter off. YOU choose it (see the largest deviation). */
        public static double SIZE_TOLERANCE = Double.NaN;
        /** Persistence: seen in PERSIST_HITS of the last PERSIST_FRAMES frames within PERSIST_MAX_DIST_PX. Any NaN = off. */
        public static double PERSIST_HITS = Double.NaN, PERSIST_FRAMES = Double.NaN, PERSIST_MAX_DIST_PX = Double.NaN;
    }

    private final ThriftyCam.Settings settings = new ThriftyCam.Settings();
    private final List<double[]> samples = new ArrayList<>();   // {y, radiusPx}
    private String calibMessage = "Square = record a sample (ball on the floor)";
    private final List<String> pasteLines = new ArrayList<>();

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        readSettings();
        ThriftyCam cam = new ThriftyCam(hardwareMap, settings);
        boolean lastCross = false, lastSquare = false, lastTriangle = false, lastShare = false;
        try {
            while (opModeInInit() || opModeIsActive()) {
                readSettings();
                boolean cross = gamepad1.cross, square = gamepad1.square;
                boolean triangle = gamepad1.triangle, share = gamepad1.share;
                if (cross && !lastCross) {
                    cam.close();
                    cam = new ThriftyCam(hardwareMap, settings);
                }

                cam.update();

                if (square && !lastSquare) recordSample(cam);
                if (triangle && !lastTriangle) fitSamples();
                if (share && !lastShare) {
                    samples.clear();
                    pasteLines.clear();
                    calibMessage = "Samples cleared";
                }
                lastCross = cross;
                lastSquare = square;
                lastTriangle = triangle;
                lastShare = share;

                show(cam);
                idle();
            }
        } finally {
            cam.close();
        }
    }

    /** Copies the Dashboard values into the Settings object (called every loop). */
    private void readSettings() {
        settings.minBrightness = CameraTune.MIN_BRIGHTNESS;
        settings.maxBrightness = CameraTune.MAX_BRIGHTNESS;
        settings.minArea = CameraTune.MIN_AREA;
        settings.maxArea = CameraTune.MAX_AREA;
        settings.minCircularity = CameraTune.MIN_CIRCULARITY;
        settings.roiLeft = CameraTune.ROI_LEFT;
        settings.roiTop = CameraTune.ROI_TOP;
        settings.roiRight = CameraTune.ROI_RIGHT;
        settings.roiBottom = CameraTune.ROI_BOTTOM;
        settings.exposureMs = CameraTune.EXPOSURE_MS;
        settings.gain = CameraTune.GAIN;
        settings.sizeA = CameraTune.SIZE_A;
        settings.sizeB = CameraTune.SIZE_B;
        settings.sizeTolerance = CameraTune.SIZE_TOLERANCE;
        settings.persistHits = CameraTune.PERSIST_HITS;
        settings.persistFrames = CameraTune.PERSIST_FRAMES;
        settings.persistMaxDistPx = CameraTune.PERSIST_MAX_DIST_PX;
        settings.liveView = true;      // TUNING ONLY
        settings.drawContours = true;  // outlines on the stream
    }

    /** Records the closest blob that passed area + circularity (not size / persistence, so an old model can't block it). */
    private void recordSample(ThriftyCam cam) {
        FloorVision.Target t = cam.getSelection().bestShape;
        if (t == null) {
            calibMessage = "No blob passed area + circularity: nothing recorded";
            return;
        }
        samples.add(new double[]{t.y, t.radiusPx});
        calibMessage = String.format(Locale.US, "Sample %d: y %.0f, radius %.1f", samples.size(), t.y, t.radiusPx);
    }

    private void fitSamples() {
        double[] ys = new double[samples.size()], rs = new double[samples.size()];
        double yMin = Double.POSITIVE_INFINITY, yMax = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < ys.length; i++) {
            ys[i] = samples.get(i)[0];
            rs[i] = samples.get(i)[1];
            yMin = Math.min(yMin, ys[i]);
            yMax = Math.max(yMax, ys[i]);
        }
        FloorVision.SizeByRow fit = FloorVision.SizeByRow.fit(ys, rs);
        pasteLines.clear();
        if (!fit.isCalibrated()) {
            calibMessage = "Fit FAILED: need " + FloorVision.SizeByRow.MIN_SAMPLES
                    + "+ samples at DIFFERENT rows (have " + samples.size() + ")";
            return;
        }
        double worst = fit.largestDeviation(ys, rs);
        CameraTune.SIZE_A = fit.a;   // used at once in this session; SIZE_TOLERANCE stays your choice
        CameraTune.SIZE_B = fit.b;
        calibMessage = String.format(Locale.US, "Fit from %d samples, rows %.0f..%.0f (in use now)", samples.size(), yMin, yMax);
        pasteLines.add(String.format(Locale.US, "sizeA = %.4f;", fit.a));
        pasteLines.add(String.format(Locale.US, "sizeB = %.6f;", fit.b));
        pasteLines.add(String.format(Locale.US, "// largest observed deviation: %.3f (%.1f%%). Choose sizeTolerance yourself (not set by this tool).",
                worst, worst * 100.0));
    }

    private void show(ThriftyCam cam) {
        telemetry.addLine("TUNING ONLY. Camera only. Camera Stream works in INIT only.");
        telemetry.addData("Status", cam.getStatus() + (cam.getDetail().isEmpty() ? "" : " (" + cam.getDetail() + ")"));
        if (cam.needsRebuild()) telemetry.addLine("REBUILD NEEDED (brightness / ROI changed): press Cross");
        telemetry.addData("FPS", String.format(Locale.US, "%.1f", cam.getFps()));
        telemetry.addData("Exposure / gain", cam.getCameraControlNote());

        FloorVision.Selection s = cam.getSelection();
        telemetry.addData("Blobs raw / POLLEN", s.rawCount + " / " + s.filteredCount());
        telemetry.addData("Rejected", String.format(Locale.US, "area %d, round %d, size %d, persist %d, bad %d",
                s.areaRejects, s.circularityRejects, s.sizeRejects, s.persistenceRejects, s.badRadius));
        telemetry.addData("Size-by-row filter", cam.isSizeFilterOn() ? "ON"
                : (cam.getSizeModel().isCalibrated() ? "OFF (SIZE_TOLERANCE unset)" : "OFF (not calibrated)"));
        telemetry.addData("Persistence filter", cam.isPersistenceOn() ? "ON" : "OFF (a setting is NaN or invalid)");

        FloorVision.Target t = cam.getBestPollen();
        if (t == null) {
            telemetry.addLine("Closest: none");
        } else {
            telemetry.addData("Closest x, y", String.format(Locale.US, "%.0f, %.0f px", t.x, t.y));
            telemetry.addData("Closest radius", String.format(Locale.US, "%.1f px (area %.0f)", t.radiusPx, t.areaPx));
            telemetry.addData("Closest circularity", String.format(Locale.US, "%.2f", t.circularity));
            telemetry.addData("Closest xError", String.format(Locale.US, "%+.2f", t.xError));
            double dev = cam.getSizeModel().relativeDeviation(t.y, t.radiusPx);
            if (!Double.isNaN(dev)) telemetry.addData("Closest size deviation", String.format(Locale.US, "%.3f", dev));
        }

        telemetry.addData("Size calibration", calibMessage);
        telemetry.addData("Samples", samples.size() + " (Square add, Triangle fit, Share clear)");
        for (String l : pasteLines) telemetry.addLine(l);
        telemetry.addLine("Order: exposure, brightness, size, roundness, ROI. Brightness/ROI change: press Cross.");
        telemetry.update();
    }
}
