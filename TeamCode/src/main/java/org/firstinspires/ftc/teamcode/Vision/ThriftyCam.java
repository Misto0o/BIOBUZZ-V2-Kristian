package org.firstinspires.ftc.teamcode.Vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.Utils.FloorVision;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.Scalar;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * ThriftyCam (OV9281, MONOCHROME UVC webcam): finds POLLEN by BRIGHTNESS. Compiles; NOT verified on
 * the robot. NOT wired into any match OpMode.
 *
 * The camera cannot see colour. The assumption (UNVERIFIED) is that yellow POLLEN looks much brighter
 * in grayscale than red / blue NECTAR. Infrared sensitivity and glossy highlights could break it.
 *
 * Pipeline (SDK 12.0.0 ColorBlobLocatorProcessor, names checked against the SDK 12.0.0 jars):
 * YCrCb window on Y only (Cr, Cb 0..255) -> small Gaussian blur -> OPENING morph -> external contours.
 * The area, circularity, size-by-row and persistence filters run here in Java
 * ({@link FloorVision#filter}), in that order, so they can change while running. The brightness window, ROI, blur and morph sizes are baked into the processor:
 * changing them needs a new ThriftyCam ({@link #needsRebuild()}).
 *
 * Match rules: live view defaults to OFF (R704.D: no continuous video stream). Only a TUNING ONLY
 * OpMode turns it on. UVC stream only (R707 / R708). No FTC Dashboard here.
 *
 * Production default: every threshold is NaN, so no portal is built and nothing is detected.
 */
public class ThriftyCam {

    /** Hardware-config name of the webcam. UNVERIFIED (SDK default name for a webcam). */
    public static final String WEBCAM_NAME = "Webcam 1";
    /** Stream size and format. 640x480 MJPEG (a choice, not measured: check the FPS on the robot). */
    public static final int FRAME_WIDTH = 640, FRAME_HEIGHT = 480;

    /**
     * Plain settings, read by the constructor and (for the live fields) by every update().
     * Every threshold starts NaN (UNVERIFIED): detection does nothing until all are set.
     */
    public static class Settings {
        // Baked into the processor (change = rebuild)
        /** Y (brightness) window, 0..255. NaN = unset: no portal is built. */
        public double minBrightness = Double.NaN, maxBrightness = Double.NaN;
        /** Region of interest in pixels (left, top, right, bottom). Any NaN = whole frame. */
        public double roiLeft = Double.NaN, roiTop = Double.NaN, roiRight = Double.NaN, roiBottom = Double.NaN;
        /** Blur and opening-morph kernel sizes (px). Processing choice, NOT measured. */
        public int blurSize = 5, erodeSize = 3, dilateSize = 3;
        /** Draw contours on the live view / camera stream (tuning only, no effect without a viewer). */
        public boolean drawContours = false;
        /** RC-screen live view. Default false (R704.D). Only a TUNING ONLY OpMode sets true. */
        public boolean liveView = false;

        // Live (read every update)
        /** Contour area window (px at 640x480). NaN = nothing passes. */
        public double minArea = Double.NaN, maxArea = Double.NaN;
        /** Minimum circularity 0..1. NaN = nothing passes. */
        public double minCircularity = Double.NaN;
        /** Manual exposure (ms). NaN = leave the camera's auto exposure alone. */
        public double exposureMs = Double.NaN;
        /** Manual gain (camera units). NaN = leave it alone. Usually needs manual exposure to have an effect. */
        public double gain = Double.NaN;
        /** Size-by-row model radius = sizeA + sizeB * y (px), from Tune: V2 Camera. NaN = not calibrated: no size filtering. */
        public double sizeA = Double.NaN, sizeB = Double.NaN;
        /** Relative radius tolerance for the size-by-row model (0.2 = 20%). NaN = no size filtering. */
        public double sizeTolerance = Double.NaN;
        /** Persistence: seen in at least persistHits of the last persistFrames frames, within persistMaxDistPx. Any NaN = off. */
        public double persistHits = Double.NaN, persistFrames = Double.NaN, persistMaxDistPx = Double.NaN;

        public Settings copy() {
            Settings s = new Settings();
            s.minBrightness = minBrightness; s.maxBrightness = maxBrightness;
            s.roiLeft = roiLeft; s.roiTop = roiTop; s.roiRight = roiRight; s.roiBottom = roiBottom;
            s.blurSize = blurSize; s.erodeSize = erodeSize; s.dilateSize = dilateSize;
            s.drawContours = drawContours; s.liveView = liveView;
            s.minArea = minArea; s.maxArea = maxArea; s.minCircularity = minCircularity;
            s.exposureMs = exposureMs; s.gain = gain;
            s.sizeA = sizeA; s.sizeB = sizeB; s.sizeTolerance = sizeTolerance;
            s.persistHits = persistHits; s.persistFrames = persistFrames; s.persistMaxDistPx = persistMaxDistPx;
            return s;
        }

        /** True if a field baked into the processor / portal differs from o. */
        public boolean processorDiffers(Settings o) {
            return !FloorVision.sameSetting(minBrightness, o.minBrightness)
                    || !FloorVision.sameSetting(maxBrightness, o.maxBrightness)
                    || !FloorVision.sameSetting(roiLeft, o.roiLeft) || !FloorVision.sameSetting(roiTop, o.roiTop)
                    || !FloorVision.sameSetting(roiRight, o.roiRight) || !FloorVision.sameSetting(roiBottom, o.roiBottom)
                    || blurSize != o.blurSize || erodeSize != o.erodeSize || dilateSize != o.dilateSize
                    || drawContours != o.drawContours || liveView != o.liveView;
        }
    }

    public enum Status { NOT_CONFIGURED, BRIGHTNESS_UNSET, STARTING, STREAMING, DISABLED, ERROR, CLOSED }

    private final Settings settings;     // caller's object: live fields read each update()
    private final Settings built;        // snapshot of what the processor was built with
    private VisionPortal portal;
    private ColorBlobLocatorProcessor processor;
    private Status status;
    private String detail = "";
    private boolean enabled = true;
    private boolean closed = false;
    private double appliedExposureMs = Double.NaN, appliedGain = Double.NaN;
    private String cameraControlNote = "auto (not set)";
    private List<FloorVision.Target> pollen = Collections.emptyList();
    private FloorVision.Selection selection = FloorVision.Selection.EMPTY;
    private final FloorVision.Persistence persistence = new FloorVision.Persistence();

    /**
     * Builds the portal if the brightness window is valid. Never throws for a missing camera: the
     * status says NOT_CONFIGURED and every getter returns "nothing".
     */
    public ThriftyCam(HardwareMap hardwareMap, Settings settings) {
        this.settings = settings != null ? settings : new Settings();
        this.built = this.settings.copy();

        if (!FloorVision.validBrightnessWindow(built.minBrightness, built.maxBrightness)) {
            status = Status.BRIGHTNESS_UNSET;
            detail = "min/max brightness NaN or outside 0..255: no portal built";
            return;
        }
        WebcamName cam;
        try {
            cam = hardwareMap.get(WebcamName.class, WEBCAM_NAME);
        } catch (RuntimeException e) {
            status = Status.NOT_CONFIGURED;
            detail = "no webcam named \"" + WEBCAM_NAME + "\": " + e.getMessage();
            return;
        }
        try {
            processor = new ColorBlobLocatorProcessor.Builder()
                    .setTargetColorRange(new ColorRange(ColorSpace.YCrCb,
                            new Scalar(built.minBrightness, 0, 0),
                            new Scalar(built.maxBrightness, 255, 255)))
                    .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                    .setRoi(roi(built))
                    .setBlurSize(built.blurSize)
                    .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.OPENING)
                    .setErodeSize(built.erodeSize)
                    .setDilateSize(built.dilateSize)
                    .setDrawContours(built.drawContours)
                    .build();
            portal = new VisionPortal.Builder()
                    .setCamera(cam)
                    .setCameraResolution(new Size(FRAME_WIDTH, FRAME_HEIGHT))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .enableLiveView(built.liveView)
                    .addProcessor(processor)
                    .build();
            status = Status.STARTING;
        } catch (RuntimeException e) {
            status = Status.ERROR;
            detail = "portal build failed: " + e.getMessage();
            closeQuietly();
        }
    }

    /** ROI from the settings, or the whole frame if any edge is NaN or the box is empty. */
    private static ImageRegion roi(Settings s) {
        double l = s.roiLeft, t = s.roiTop, r = s.roiRight, b = s.roiBottom;
        if (Double.isNaN(l) || Double.isNaN(t) || Double.isNaN(r) || Double.isNaN(b)) return ImageRegion.entireFrame();
        int li = clamp((int) Math.round(l), 0, FRAME_WIDTH), ri = clamp((int) Math.round(r), 0, FRAME_WIDTH);
        int ti = clamp((int) Math.round(t), 0, FRAME_HEIGHT), bi = clamp((int) Math.round(b), 0, FRAME_HEIGHT);
        if (ri <= li || bi <= ti) return ImageRegion.entireFrame();
        return ImageRegion.asImageCoordinates(li, ti, ri, bi);
    }

    private static int clamp(int v, int lo, int hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** Call once per loop. Reads the latest blobs, filters them, and applies exposure / gain once streaming. */
    public void update() {
        persistence.configure(settings.persistHits, settings.persistFrames, settings.persistMaxDistPx);
        if (portal == null || closed) {
            clearResults();
            return;
        }
        VisionPortal.CameraState state;
        try {
            state = portal.getCameraState();
        } catch (RuntimeException e) {
            status = Status.ERROR;
            detail = "camera state: " + e.getMessage();
            clearResults();
            return;
        }
        if (state == VisionPortal.CameraState.ERROR) {
            status = Status.ERROR;
            detail = "camera reported ERROR";
        } else if (state == VisionPortal.CameraState.STREAMING) {
            status = enabled ? Status.STREAMING : Status.DISABLED;
            applyCameraControls();
        } else {
            status = Status.STARTING;
            detail = String.valueOf(state);
        }
        if (status != Status.STREAMING) {
            clearResults();
            return;
        }

        List<ColorBlobLocatorProcessor.Blob> blobs = processor.getBlobs();
        List<FloorVision.Target> raw = new ArrayList<>();
        if (blobs != null) {
            for (ColorBlobLocatorProcessor.Blob b : blobs) {
                Circle c = b.getCircle();
                if (c == null) continue;
                raw.add(new FloorVision.Target(c.getX(), c.getY(), c.getRadius(), b.getContourArea(),
                        b.getCircularity(), FRAME_WIDTH));
            }
        }
        selection = FloorVision.filter(raw, settings.minArea, settings.maxArea, settings.minCircularity,
                getSizeModel(), settings.sizeTolerance, persistence);
        pollen = selection.kept;
    }

    private void clearResults() {
        pollen = Collections.emptyList();
        selection = FloorVision.Selection.EMPTY;
        persistence.reset();
    }

    /** The size-by-row model from the (live) settings; UNSET while sizeA or sizeB is NaN. */
    public FloorVision.SizeByRow getSizeModel() {
        return new FloorVision.SizeByRow(settings.sizeA, settings.sizeB);
    }

    /** True if the size-by-row filter is active (model calibrated and tolerance set). */
    public boolean isSizeFilterOn() {
        return !getSizeModel().isDisabled(settings.sizeTolerance);
    }

    /** True if the persistence filter is active (all three settings valid). */
    public boolean isPersistenceOn() {
        return persistence.isEnabled();
    }

    /** Blobs from the processor this frame (before any Java filter). */
    public int getRawCount() {
        return selection.rawCount;
    }

    /** Blobs that passed every filter this frame (= getAllPollen().size()). */
    public int getFilteredCount() {
        return selection.filteredCount();
    }

    /** This frame's counts per filter (rawCount, areaRejects, circularityRejects, sizeRejects, persistenceRejects, ...). */
    public FloorVision.Selection getSelection() {
        return selection;
    }

    /** Sends exposure / gain when the (live) setting changed. NaN = not touched. Never blocks. */
    private void applyCameraControls() {
        double exp = settings.exposureMs, g = settings.gain;
        try {
            if (!Double.isNaN(exp) && !FloorVision.sameSetting(exp, appliedExposureMs)) {
                ExposureControl ec = portal.getCameraControl(ExposureControl.class);
                if (ec == null || !ec.isExposureSupported()) {
                    cameraControlNote = "manual exposure NOT supported by this camera";
                } else {
                    if (ec.getMode() != ExposureControl.Mode.Manual) ec.setMode(ExposureControl.Mode.Manual);
                    long ms = Math.max(ec.getMinExposure(TimeUnit.MILLISECONDS),
                            Math.min(ec.getMaxExposure(TimeUnit.MILLISECONDS), Math.round(exp)));
                    boolean ok = ec.setExposure(ms, TimeUnit.MILLISECONDS);
                    cameraControlNote = "exposure " + ms + " ms " + (ok ? "set" : "REFUSED");
                }
                appliedExposureMs = exp;
            }
            if (!Double.isNaN(g) && !FloorVision.sameSetting(g, appliedGain)) {
                GainControl gc = portal.getCameraControl(GainControl.class);
                if (gc == null) {
                    cameraControlNote += "; gain NOT supported";
                } else {
                    int gi = Math.max(gc.getMinGain(), Math.min(gc.getMaxGain(), (int) Math.round(g)));
                    boolean ok = gc.setGain(gi);
                    cameraControlNote += "; gain " + gi + (ok ? " set" : " REFUSED");
                }
                appliedGain = g;
            }
        } catch (RuntimeException e) {
            cameraControlNote = "camera control failed: " + e.getMessage();
            appliedExposureMs = exp;   // don't retry every loop
            appliedGain = g;
        }
    }

    public boolean hasPollen() {
        return !pollen.isEmpty();
    }

    /** Largest radius (closest) POLLEN, or null. */
    public FloorVision.Target getBestPollen() {
        return FloorVision.nearest(pollen);
    }

    /** All POLLEN that passed the filters, largest radius first. Never null. */
    public List<FloorVision.Target> getAllPollen() {
        return pollen;
    }

    /** Frames per second from the portal; NaN without a portal. */
    public double getFps() {
        if (portal == null || closed) return Double.NaN;
        try {
            return portal.getFps();
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }

    public Status getStatus() {
        return status;
    }

    /** Extra text for telemetry (why it's not streaming). */
    public String getDetail() {
        return detail;
    }

    public String getCameraControlNote() {
        return cameraControlNote;
    }

    /** True if a processor field (brightness, ROI, blur, morph, drawing, live view) changed since construction. */
    public boolean needsRebuild() {
        return settings.processorDiffers(built);
    }

    /** Turns the processor on / off (saves CPU while off; the camera keeps streaming). */
    public void setEnabled(boolean on) {
        enabled = on;
        if (portal == null || closed) return;
        try {
            portal.setProcessorEnabled(processor, on);
        } catch (RuntimeException ignored) {
            // status is updated in update()
        }
        if (!on) clearResults();
    }

    /** Closes the camera. Safe to call more than once. */
    public void close() {
        if (closed) return;
        closed = true;
        closeQuietly();
        status = Status.CLOSED;
        clearResults();
    }

    private void closeQuietly() {
        VisionPortal p = portal;
        portal = null;
        if (p != null) {
            try {
                p.close();
            } catch (RuntimeException ignored) {
                // already closing
            }
        }
    }
}
