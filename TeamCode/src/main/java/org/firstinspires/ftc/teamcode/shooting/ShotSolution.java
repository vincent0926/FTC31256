package org.firstinspires.ftc.teamcode.shooting;

/** ShotSolver 的輸出 */
public final class ShotSolution {
    /** 砲台目標角（弧度，相對車頭，已 normalize 到 (-π, π]） */
    public final double turretAngleRad;
    /** 砲台角速度前饋（弧度／秒），用來抵銷底盤旋轉 */
    public final double turretFeedforwardRadPerSec;
    public final double hoodDeg;
    public final double rps;
    public final double distanceIn;
    public final double timeOfFlightSec;

    public ShotSolution(double turretAngleRad, double turretFeedforwardRadPerSec,
                        double hoodDeg, double rps, double distanceIn, double timeOfFlightSec) {
        this.turretAngleRad = turretAngleRad;
        this.turretFeedforwardRadPerSec = turretFeedforwardRadPerSec;
        this.hoodDeg = hoodDeg;
        this.rps = rps;
        this.distanceIn = distanceIn;
        this.timeOfFlightSec = timeOfFlightSec;
    }
}
