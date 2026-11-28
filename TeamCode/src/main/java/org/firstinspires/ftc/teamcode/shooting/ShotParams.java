package org.firstinspires.ftc.teamcode.shooting;

/** 查表結果：某距離下的仰角（度）、飛輪轉速（RPS）、球飛行時間（秒） */
public final class ShotParams {
    public final double hoodDeg, rps, timeOfFlightSec;

    public ShotParams(double hoodDeg, double rps, double timeOfFlightSec) {
        this.hoodDeg = hoodDeg;
        this.rps = rps;
        this.timeOfFlightSec = timeOfFlightSec;
    }
}
