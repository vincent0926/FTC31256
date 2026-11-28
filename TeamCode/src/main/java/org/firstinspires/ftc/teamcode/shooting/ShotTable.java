package org.firstinspires.ftc.teamcode.shooting;

/**
 * 距離 → 仰角、轉速、飛行時間 的查表（純 Java）。
 * 線性插值；超出範圍夾在端點；資料不合法（長度不同、少於 2 筆、距離未遞增）丟 IllegalArgumentException。
 */
public class ShotTable {

    public ShotTable(double[] distanceIn, double[] hoodDeg, double[] rps, double[] timeOfFlightSec) {
        // TODO: 驗證並保存
    }

    public ShotParams lookup(double distanceIn) {
        // TODO
        return new ShotParams(0, 0, 0);
    }
}
