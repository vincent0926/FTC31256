package org.firstinspires.ftc.teamcode.shooting;

import org.firstinspires.ftc.teamcode.localization.Pose2d;

/**
 * 射擊解算（純 Java，不依賴硬體）：位姿＋底盤速度＋目標 → 旋轉角、仰角、轉速。
 *
 * ── 移動中射擊（shoot on the move）的原理 ──
 * 球離開砲台時，除了被飛輪打出去的速度，還會「繼承」底盤當下的速度（就像在行進的車上往外丟東西）。
 * 球在空中飛 tof 秒，這段時間會被底盤速度多帶走 v × tof 的距離。
 * 所以不能瞄真的球門，要瞄一個往反方向偏 v × tof 的「虛擬球門」，被帶歪之後剛好落進真的球門：
 *
 *   虛擬球門 = 真實球門 − 底盤速度 × 飛行時間
 *
 *   例：車子往 +x 走 20 in/s，飛行時間 0.5 s → 球會被帶往 +x 10 英吋
 *       → 瞄準點往 −x 偏 10 英吋
 *
 *          虛擬球門 ●←── 10 in ──● 真實球門
 *                    ↖           ↗
 *                      瞄這裡    球實際的落點
 *                        ↖     ↗
 *                         車子 ──→ 20 in/s
 *
 * ── 為什麼要迭代 ──
 * 飛行時間要用距離查表，但距離要等算出虛擬球門才知道，兩者互相依賴（雞生蛋問題）。
 * 解法是反覆逼近：用目前的距離查飛行時間 → 算虛擬球門 → 用新的距離再查一次飛行時間 → …
 * 飛行時間隨距離變化很慢，所以每次修正都比上一次小很多，通常 3 次就收斂（SOLVER_ITERATIONS）。
 * 靜止時速度為 0，虛擬球門就是真實球門，迭代不會改變任何東西。
 *
 * ── 這裡的速度為什麼一定要是場地座標 ──
 * 虛擬球門是在場地上算的，所以速度也要用場地座標（PoseEstimator 給的 vx、vy 就是場地座標）。
 * 若用車子自己的前後、左右速度，車頭一轉方向，偏移就會跑到錯的方向。
 *
 * ── 輸出 ──
 * 砲台角 = normalize(atan2(dy, dx) − robot.heading)：場地上的球門方向減掉車頭方向 = 相對車頭要轉幾度。
 * 前饋 = −omega：車身逆時針轉多快，砲台就要相對車身順時針轉多快，才能一直指著同一個點。
 *
 * ── 已知簡化（M6 上機時若準度不夠再考慮）──
 *  - 把出手點當成車子中心；砲台若不在中心，近距離會有幾英吋誤差
 *  - 車子原地旋轉時，偏離中心的砲台會有額外的切線速度，這裡沒算
 *  - 沒有補償「下指令 → 球真的出手」的延遲（砲台轉到位、送球需要時間）
 * 機器人剛好在目標點上時不會產生 NaN（atan2(0, 0) = 0）。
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
