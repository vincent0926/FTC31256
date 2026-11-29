package org.firstinspires.ftc.teamcode.shooting;

import com.seattlesolvers.solverslib.util.InterpLUT;

/**
 * 距離 → 仰角、轉速、飛行時間 的查表（純 Java）。
 * 線性插值；超出範圍夾在端點；資料不合法（長度不同、少於 2 筆、距離未遞增）丟 IllegalArgumentException。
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
