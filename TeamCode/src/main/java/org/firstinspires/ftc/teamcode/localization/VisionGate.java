package org.firstinspires.ftc.teamcode.localization;

/** 決定一筆視覺量測能不能採用（純 Java）：速度太快、tag 太少、分數太低、距離太遠都不採用 */
public class VisionGate {

    public VisionGate(double maxSpeedInPerSec, double maxOmegaRadPerSec,
                      int minTags, double minDecisionMargin, double maxDistanceIn) {
        // TODO: 保存門檻
    }

    public boolean accept(VisionMeasurement m, double speedInPerSec, double omegaRadPerSec) {
        // TODO
        return false;
    }
}
