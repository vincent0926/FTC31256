package org.firstinspires.ftc.teamcode.localization;

/** 一筆 AprilTag 位姿量測（已轉成 Pedro 座標），frameNanos 為影格拍攝時間（System.nanoTime 基準） */
public final class VisionMeasurement {
    public final Pose2d pose;
    public final long frameNanos;
    public final int tagCount;
    public final double minDecisionMargin;
    public final double avgDistanceIn;

    public VisionMeasurement(Pose2d pose, long frameNanos, int tagCount,
                             double minDecisionMargin, double avgDistanceIn) {
        this.pose = pose;
        this.frameNanos = frameNanos;
        this.tagCount = tagCount;
        this.minDecisionMargin = minDecisionMargin;
        this.avgDistanceIn = avgDistanceIn;
    }
}
