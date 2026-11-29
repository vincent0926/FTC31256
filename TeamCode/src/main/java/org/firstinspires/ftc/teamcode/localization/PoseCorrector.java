package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.shooting.AngleMath;

/** 位姿修正的數學（純 Java） */
public final class PoseCorrector {

    private PoseCorrector() {}

    /**
     * 新位姿 = current + gain × (measured − historicalAtFrame)。
     * 航向差要用最短角度差（179° 與 −179° 差 2°，不是 358°）。
     *
     * 為什麼減的是 historicalAtFrame 而不是 current：
     * 影格是延遲前拍的，measured 要跟「拍照當下」的里程計比，才知道里程計偏了多少；
     * 這段延遲期間機器人照樣在動，那段移動 current 已經算進去了，所以把偏差加到 current 上就好。
     */
    public static Pose2d correct(Pose2d current, Pose2d historicalAtFrame, Pose2d measured,
                                 double posGain, double headingGain) {
        double dx = measured.x - historicalAtFrame.x;
        double dy = measured.y - historicalAtFrame.y;
        double dHeading = AngleMath.angleDiff(measured.heading, historicalAtFrame.heading);

        return new Pose2d(
                current.x + posGain * dx,
                current.y + posGain * dy,
                AngleMath.normalize(current.heading + headingGain * dHeading));
    }
}
