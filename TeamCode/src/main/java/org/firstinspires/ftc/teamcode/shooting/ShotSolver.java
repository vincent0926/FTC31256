package org.firstinspires.ftc.teamcode.shooting;

import org.firstinspires.ftc.teamcode.localization.Pose2d;

/**
 * 射擊解算（純 Java，不依賴硬體）：位姿＋底盤速度＋目標 → 旋轉角、仰角、轉速。
 *
 * 移動中射擊的做法：球出手後會帶著底盤速度，所以要瞄準「虛擬目標」
 *   虛擬目標 = 真實目標 − 底盤速度 × 飛行時間
 * 飛行時間又取決於距離，所以迭代數次：
 *   1. 以目前距離查飛行時間
 *   2. 算虛擬目標
 *   3. 以虛擬目標重新算距離
 * 最後 turretAngle = normalize(atan2(dy, dx) − robot.heading)；前饋 = −omega。
 * 注意：機器人剛好在目標點上時不得產生 NaN。
 */
public class ShotSolver {

    private final ShotTable table;   // 距離 → 仰角、轉速、飛行時間
    private final int iterations;    // 虛擬目標迭代次數（3 次通常就收斂）

    public ShotSolver(ShotTable table, int iterations) {
        this.table = table;
        this.iterations = iterations;
    }

    /**
     * @param robot          機器人位姿（Pedro 座標，英吋、弧度）
     * @param vxInPerSec     場地座標 X 方向速度（不是車子前後）
     * @param vyInPerSec     場地座標 Y 方向速度（不是車子左右）
     * @param omegaRadPerSec 底盤角速度，逆時針為正
     * @param goalX          球門 X（英吋）
     * @param goalY          球門 Y（英吋）
     */
    public ShotSolution solve(Pose2d robot, double vxInPerSec, double vyInPerSec,
                              double omegaRadPerSec, double goalX, double goalY) {
        // 1. 先直接瞄真實球門，查出第一個飛行時間，迴圈才有值可以用
        double aimX = goalX;
        double aimY = goalY;
        ShotParams p = table.lookup(Math.hypot(aimX - robot.x, aimY - robot.y));

        // 2. 迭代修正成虛擬球門：球出手後會被底盤速度帶走「速度 × 飛行時間」，
        //    所以往反方向扣掉。每次都從真實球門扣（不是從上一次的 aim 扣），
        //    只是用更準的飛行時間重算。靜止時速度為 0，aim 永遠等於真實球門。
        for (int i = 0; i < iterations; i++) {
            aimX = goalX - vxInPerSec * p.timeOfFlightSec;
            aimY = goalY - vyInPerSec * p.timeOfFlightSec;
            p = table.lookup(Math.hypot(aimX - robot.x, aimY - robot.y));   // 新距離 → 新飛行時間
        }

        // 3. 機器人到最終虛擬球門的差距
        double dx = aimX - robot.x;
        double dy = aimY - robot.y;
        double distance = Math.hypot(dx, dy);

        // 4. 砲台角度：場地上的球門方向 − 車頭方向 = 相對車頭的角度；
        //    normalize 讓跨越 ±180° 時走最短的一邊（atan2(0, 0) = 0，站在球門上也不會 NaN）
        double turretAngle = AngleMath.normalize(Math.atan2(dy, dx) - robot.heading);

        // 5. 前饋：車身逆時針轉，砲台相對車身要順時針轉同樣速度，才能一直指著球門
        double feedforward = -omegaRadPerSec;

        // 順序照 ShotSolution 建構子：角度、前饋、仰角、轉速、距離、飛行時間（全是 double，放錯不會報錯）
        return new ShotSolution(turretAngle, feedforward,
                p.hoodDeg, p.rps, distance, p.timeOfFlightSec);
    }
}
