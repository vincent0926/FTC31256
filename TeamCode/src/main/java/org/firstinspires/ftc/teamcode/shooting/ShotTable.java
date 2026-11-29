package org.firstinspires.ftc.teamcode.shooting;

import com.seattlesolvers.solverslib.util.InterpLUT;

/**
 * 距離 → 仰角、轉速、飛行時間 的查表（純 Java）。
 * 用 SolversLib InterpLUT（單調三次樣條插值，點與點之間走平滑曲線，不會凸出兩端）。
 * 超出範圍夾在端點；少於 2 筆、距離沒有嚴格遞增時，createLUT() 丟 IllegalArgumentException。
 * 四個陣列長度沒有另外檢查：仰角、轉速、飛行時間比距離短會丟 ArrayIndexOutOfBoundsException，比較長的部分會被忽略。
 */
public class ShotTable {

    private final InterpLUT hoodLut = new InterpLUT();
    private final InterpLUT rpsLut = new InterpLUT();
    private final InterpLUT tofLut = new InterpLUT();

    public ShotTable(double[] distanceIn, double[] hoodDeg, double[] rps,
                     double[] timeOfFlightSec) {
        for (int i = 0; i < distanceIn.length; i++) {
            hoodLut.add(distanceIn[i], hoodDeg[i]);
            rpsLut.add(distanceIn[i], rps[i]);
            tofLut.add(distanceIn[i], timeOfFlightSec[i]);
        }
        hoodLut.createLUT();
        rpsLut.createLUT();
        tofLut.createLUT();
    }

    public ShotParams lookup(double distanceIn) {
        return new ShotParams(
                hoodLut.get(distanceIn),
                rpsLut.get(distanceIn),
                tofLut.get(distanceIn));
    }
}
