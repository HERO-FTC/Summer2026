package org.firstinspires.ftc.teamcode.Autonomous;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

import java.util.ArrayList;
import java.util.List;

final class BallVisionPipeline extends OpenCvPipeline {
    enum Color { RED, YELLOW, BLUE }

    // Set this to the actual test ball diameter to calibrate distance.
    private static final double BALL_DIAMETER_CM = 12.7;
    private static final double FOCAL_LENGTH_AT_1280 = 850.0;
    private static final double MIN_AREA = 140;
    private static final double MIN_CIRCULARITY = 0.50;

    private final Color requestedColor;
    private volatile Detection latest = Detection.empty(0);

    BallVisionPipeline(Color requestedColor) {
        this.requestedColor = requestedColor;
    }

    Detection getLatest() {
        return latest;
    }

    @Override
    public Mat processFrame(Mat input) {
        Mat blurred = new Mat();
        Mat hsv = new Mat();
        Mat mask = new Mat();
        Mat redWrapMask = new Mat();
        Mat kernel = Imgproc.getStructuringElement(Imgproc.MORPH_ELLIPSE, new Size(5, 5));
        try {
            Imgproc.GaussianBlur(input, blurred, new Size(5, 5), 0);
            Imgproc.cvtColor(blurred, hsv, Imgproc.COLOR_RGB2HSV);

            switch (requestedColor) {
                case RED:
                    Core.inRange(hsv, new Scalar(0, 100, 80), new Scalar(12, 255, 255), mask);
                    Core.inRange(hsv, new Scalar(168, 100, 80), new Scalar(180, 255, 255), redWrapMask);
                    Core.bitwise_or(mask, redWrapMask, mask);
                    break;
                case YELLOW:
                    Core.inRange(hsv, new Scalar(18, 90, 80), new Scalar(35, 255, 255), mask);
                    break;
                case BLUE:
                    Core.inRange(hsv, new Scalar(95, 90, 50), new Scalar(135, 255, 255), mask);
                    break;
            }
            Candidate best = findBest(mask, kernel, requestedColor);

            long timestamp = System.nanoTime();
            if (best == null) {
                latest = Detection.empty(timestamp);
            } else {
                double focalLength = FOCAL_LENGTH_AT_1280 * input.cols() / 1280.0;
                double centerX = best.rect.x + best.rect.width / 2.0;
                double angle = Math.toDegrees(Math.atan2(centerX - input.cols() / 2.0, focalLength));
                double distance = BALL_DIAMETER_CM * focalLength / best.rect.width;
                latest = new Detection(best.color, angle, distance, timestamp);
                Imgproc.rectangle(input, best.rect.tl(), best.rect.br(), new Scalar(0, 255, 0), 2);
            }
            return input;
        } finally {
            blurred.release();
            hsv.release();
            mask.release();
            redWrapMask.release();
            kernel.release();
        }
    }

    private Candidate findBest(Mat mask, Mat kernel, Color color) {
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_CLOSE, kernel);
        Imgproc.morphologyEx(mask, mask, Imgproc.MORPH_OPEN, kernel);

        List<MatOfPoint> contours = new ArrayList<>();
        Mat hierarchy = new Mat();
        try {
            Imgproc.findContours(mask, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
            Candidate best = null;
            for (MatOfPoint contour : contours) {
                double area = Imgproc.contourArea(contour);
                if (area < MIN_AREA) continue;

                Rect rect = Imgproc.boundingRect(contour);
                double ratio = (double) rect.width / rect.height;
                if (ratio < 0.65 || ratio > 1.50) continue;

                MatOfPoint2f curve = new MatOfPoint2f(contour.toArray());
                double perimeter;
                try {
                    perimeter = Imgproc.arcLength(curve, true);
                } finally {
                    curve.release();
                }
                if (perimeter <= 0 || 4 * Math.PI * area / (perimeter * perimeter) < MIN_CIRCULARITY) {
                    continue;
                }
                if (best == null || area > best.area) {
                    best = new Candidate(color, rect, area);
                }
            }
            return best;
        } finally {
            for (MatOfPoint contour : contours) {
                contour.release();
            }
            hierarchy.release();
        }
    }

    private static final class Candidate {
        final Color color;
        final Rect rect;
        final double area;

        Candidate(Color color, Rect rect, double area) {
            this.color = color;
            this.rect = rect;
            this.area = area;
        }
    }

    static final class Detection {
        final Color color;
        final double angleDegrees;
        final double distanceCm;
        final long timestampNanos;

        Detection(Color color, double angleDegrees, double distanceCm, long timestampNanos) {
            this.color = color;
            this.angleDegrees = angleDegrees;
            this.distanceCm = distanceCm;
            this.timestampNanos = timestampNanos;
        }

        static Detection empty(long timestamp) {
            return new Detection(null, 0, 0, timestamp);
        }

        boolean isFresh(long now) {
            return timestampNanos != 0 && now - timestampNanos <= 350_000_000L;
        }
    }
}