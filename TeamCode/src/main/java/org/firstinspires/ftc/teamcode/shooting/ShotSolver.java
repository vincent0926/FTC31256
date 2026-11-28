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

    public ShotSolver(ShotTable table, int iterations) {
        // TODO
    }

    public ShotSolution solve(Pose2d robot, double vxInPerSec, double vyInPerSec,
                              double omegaRadPerSec, double goalX, double goalY) {
        // TODO
        return new ShotSolution(0, 0, 0, 0, 0, 0);
    }
}
