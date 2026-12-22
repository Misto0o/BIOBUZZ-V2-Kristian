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
 * TUNING ONLY. ThriftyCam brightness tuning. Camera only, nothing moves.
 * Do it in INIT: the Driver Station camera stream works only there. Brightness, ROI and blur need a rebuild (Cross).
 * Cross = rebuild, Square = record a size sample, Triangle = fit the samples, Share = clear them.
 */
@TeleOp(name = "Tune: V2 Camera", group = "Tuning")
public class V2CameraTuning extends LinearOpMode {
    /** Starting guesses, NOT measured values. */
    @Config("V2 Camera Tuning")
    public static class CameraTune {
        /** 0..255. */
        public static double MIN_BRIGHTNESS = 170, MAX_BRIGHTNESS = 255;
        /** Pixels at 640x480. */
        public static double MIN_AREA = 120, MAX_AREA = 30000;
        /** 0..1. */
        public static double MIN_CIRCULARITY = 0.60;
        /** Pixels. Any NaN = whole frame. */
        public static double ROI_LEFT = Double.NaN, ROI_TOP = Double.NaN, ROI_RIGHT = Double.NaN, ROI_BOTTOM = Double.NaN;
        /** Milliseconds. NaN = camera auto. */
        public static double EXPOSURE_MS = Double.NaN, GAIN = Double.NaN;
        /** radius = SIZE_A + SIZE_B * y. Triangle fills these in. */
        public static double SIZE_A = Double.NaN, SIZE_B = Double.NaN;
        /** 0.2 = 20%. NaN = size filter off. */
        public static double SIZE_TOLERANCE = Double.NaN;
        /** Any NaN = off. */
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
        settings.drawContours = true;
    }

    /** Skips the size filter, so an old model can't block new samples. */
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
        CameraTune.SIZE_A = fit.a;
        CameraTune.SIZE_B = fit.b;
        calibMessage = String.format(Locale.US, "Fit from %d samples, rows %.0f..%.0f (in use now)", samples.size(), yMin, yMax);
        pasteLines.add(String.format(Locale.US, "sizeA = %.4f;", fit.a));
        pasteLines.add(String.format(Locale.US, "sizeB = %.6f;", fit.b));
        pasteLines.add(String.format(Locale.US, "// largest observed deviation: %.3f (%.1f%%). Choose sizeTolerance yourself (not set by this tool).",
                worst, worst * 100.0));
    }

    private void show(ThriftyCam cam) {
        telemetry.addLine("TUNING ONLY. Camera only. Camera Stream works in INIT only.");
        telemetry.addLine("Cross = rebuild camera   Square = add size sample   Triangle = fit samples   Share = clear samples");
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
