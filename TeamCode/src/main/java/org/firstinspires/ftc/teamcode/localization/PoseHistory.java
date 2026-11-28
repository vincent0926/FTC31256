package org.firstinspires.ftc.teamcode.localization;

/**
 * 近期位姿的環形緩衝（純 Java，不 import SDK）。
 * 用來把「影格拍攝當時」的位姿找回來，補償影像延遲。
 */
public class PoseHistory {

    public PoseHistory(int capacity) {
        // TODO: 配置環形陣列（時間戳＋位姿）
    }

    public void add(long tNanos, Pose2d pose) {
        // TODO: 寫入；滿了就覆蓋最舊的
    }

    /**
     * 回傳 tNanos 時刻的位姿：兩樣本間線性插值（航向要處理 ±180° 繞圈）。
     * 早於最舊樣本回傳 null；晚於最新樣本回傳最新樣本。
     */
    public Pose2d at(long tNanos) {
        // TODO
        return null;
    }
}
