package org.firstinspires.ftc.teamcode.localization;

/** 位姿修正的數學（純 Java） */
public final class PoseCorrector {

    private PoseCorrector() {}

    /**
     * 新位姿 = current + gain × (measured − historicalAtFrame)。
     * 航向差要用最短角度差（179° 與 −179° 差 2°，不是 358°）。
     */
    public static Pose2d correct(Pose2d current, Pose2d historicalAtFrame, Pose2d measured,
                                 double posGain, double headingGain) {
        // TODO
        return current;
    }
}
