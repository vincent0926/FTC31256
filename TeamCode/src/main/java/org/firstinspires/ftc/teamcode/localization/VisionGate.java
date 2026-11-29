package org.firstinspires.ftc.teamcode.localization;

/** 決定一筆視覺量測能不能採用（純 Java）：速度太快、轉太快、tag 太少、距離太遠都不採用 */
public class VisionGate {

    private final double maxSpeedInPerSec;
    private final double maxOmegaRadPerSec;
    private final int minTags;
    private final double maxDistanceIn;

    public VisionGate(double maxSpeedInPerSec, double maxOmegaRadPerSec,
                      int minTags, double maxDistanceIn) {
        this.maxSpeedInPerSec = maxSpeedInPerSec;
        this.maxOmegaRadPerSec = maxOmegaRadPerSec;
        this.minTags = minTags;
        this.maxDistanceIn = maxDistanceIn;
    }

    public boolean accept(VisionMeasurement m, double speedInPerSec, double omegaRadPerSec) {
        if (m == null || m.pose == null) return false;
        if (m.tagCount < minTags) return false;
        if (m.avgDistanceIn > maxDistanceIn) return false;
        if (Math.abs(speedInPerSec) > maxSpeedInPerSec) return false;     // 動太快：影像糊、延遲誤差大
        if (Math.abs(omegaRadPerSec) > maxOmegaRadPerSec) return false;   // 轉太快：航向誤差特別大
        // NaN 不會讓上面任何一個比較成立，要另外擋
        return !(Double.isNaN(m.pose.x) || Double.isNaN(m.pose.y) || Double.isNaN(m.pose.heading));
    }
}
