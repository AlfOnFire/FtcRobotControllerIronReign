/*
 * Copyright (c) 2024 Phil Malone
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software
 */

package org.firstinspires.ftc.teamcode.robots.bumblebee.subsystem.Vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

/*
 * Adaptation of the FTC sample ConceptVisionColorLocator_Circle for a Limelight 3A.
 */
@TeleOp(name = "Bumblebee: Color-Locator (Circle) Limelight", group = "Concept")
public class ColorLocator_Circle extends LinearOpMode {

    public enum BallColor {
        RED(5), BLUE(6), YELLOW(7);
//piplline stored onto limelight
        public final int pipeline;
        BallColor(int pipeline) { this.pipeline = pipeline; }
    }

    public static final String LIMELIGHT_NAME = "limelight";
    public static final int PIPELINE_SETTLE_MS = 100;
    public static final int PIPELINE_SWITCH_TIMEOUT_MS = 500;

    /** Stand-in for ColorBlobLocatorProcessor.Blob. Pixels are image coordinates, origin top-left. */
    public static class Blob {
        public final BallColor color;
        public final double x, y;        // target center, pixels
        public final double radius;      // estimated enclosing-circle radius, pixels
        public final double areaPercent; // target area as % of the image
        public final double tx, ty;      // degrees from crosshair (+right, +up)

        Blob(BallColor color, double x, double y, double radius, double areaPercent, double tx, double ty) {
            this.color = color; this.x = x; this.y = y; this.radius = radius;
            this.areaPercent = areaPercent; this.tx = tx; this.ty = ty;
        }
    }

    private Limelight3A limelight;

    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(100);
        limelight.start();

        telemetry.setMsTransmissionInterval(100);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);

        // Runs in INIT as well as PLAY, like the sample.
        while (opModeIsActive() || opModeInInit()) {
            telemetry.addData("preview", "http://172.29.0.1:5801\n");

            List<Blob> blobs = new ArrayList<>();
            for (BallColor color : BallColor.values()) {
                if (!(opModeIsActive() || opModeInInit())) break;
                blobs.addAll(getBlobs(color));
            }

            telemetry.addData("count", blobs.size());
            telemetry.addLine("Color   Radius Center       tx     ty");
            for (Blob b : blobs) {
                telemetry.addLine(String.format("%-7s %3d    (%3d,%3d)  %5.1f  %5.1f",
                        b.color, (int) b.radius, (int) b.x, (int) b.y, b.tx, b.ty));
            }

            telemetry.update();
            sleep(100);
        }

        limelight.stop();
    }

    /** Switches to the pipeline for one color, waits for the switch to take effect, and reads its targets. */
    private List<Blob> getBlobs(BallColor color) {
        List<Blob> blobs = new ArrayList<>();

        limelight.pipelineSwitch(color.pipeline);
        long deadline = System.currentTimeMillis() + PIPELINE_SWITCH_TIMEOUT_MS;
        LLResult result = limelight.getLatestResult();
        while ((result == null || result.getPipelineIndex() != color.pipeline)
                && System.currentTimeMillis() < deadline) {
            sleep(10);
            result = limelight.getLatestResult();
        }
        if (result == null || result.getPipelineIndex() != color.pipeline) {
            telemetry.addData("warn", "%s: pipeline %d not active", color, color.pipeline);
            return blobs;
        }
        sleep(PIPELINE_SETTLE_MS);
        result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return blobs;

        for (LLResultTypes.ColorResult cr : result.getColorResults()) {
            double minX = Double.MAX_VALUE, minY = Double.MAX_VALUE, maxX = -1, maxY = -1;
            List<List<Double>> corners = cr.getTargetCorners();
            if (corners != null) {
                for (List<Double> p : corners) {
                    if (p.size() < 2) continue;
                    minX = Math.min(minX, p.get(0)); maxX = Math.max(maxX, p.get(0));
                    minY = Math.min(minY, p.get(1)); maxY = Math.max(maxY, p.get(1));
                }
            }

            double areaPct = cr.getTargetArea() > 0 ? cr.getTargetArea() : (blobs.isEmpty() ? result.getTa() : 0);
            double radius = maxX >= 0
                    ? Math.max(maxX - minX, maxY - minY) / 2.0
                    : Math.sqrt(areaPct / 100.0 * 640 * 480 / Math.PI);
            blobs.add(new Blob(color, cr.getTargetXPixels(), cr.getTargetYPixels(), radius,
                    areaPct, cr.getTargetXDegrees(), cr.getTargetYDegrees()));
        }
        return blobs;
    }
}
