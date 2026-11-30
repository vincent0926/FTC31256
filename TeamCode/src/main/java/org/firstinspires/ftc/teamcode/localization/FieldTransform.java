package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.shooting.AngleMath;

/**
 * FTC 場地座標 → Pedro 座標（純 Java）。
 *
 * 為什麼需要：同一個場地有兩套座標，數字不能直接混用。
 *
 *   FTC／Limelight 座標                Pedro 座標
 *   原點在「場地中央」                  原點在「場地角落」
 *   範圍 −72 ～ +72 英吋                範圍 0 ～ 144 英吋
 *
 *          +y                                  +y
 *           ↑                                   ↑ 144
 *   (−72,72)│ (72,72)                           │
 *     ──────┼──────→ +x                         │
 *   (−72,−72) (72,−72)                          └──────────→ +x
 *                                              (0,0)      144
 *
 *   兩套都是右手座標、逆時針為正，所以只差兩件事：
 *   1. 平移：原點差半個場地（HALF_FIELD_IN = 72）
 *   2. 旋轉：兩套的 +x 軸可能指向不同的牆，差 θ = 0／90／180／270 度（FTC_TO_PEDRO_ROT_DEG，上機決定）
 *
 * 公式：Pedro 位置 = R(θ) · FTC 位置 + (72, 72)；Pedro 航向 = FTC 航向 + θ
 *   順序一定是「先轉、再平移」：FTC 的原點在場地中央，要繞中央轉才對；
 *   先平移再轉的話，等於繞角落轉，整個場地會被轉到外面去。
 *
 * 算一次看看（θ = 90°，cos = 0、sin = 1）：
 *   FTC (10, 0) → x = 10·0 − 0·1 + 72 = 72，y = 10·1 + 0·0 + 72 = 82 → Pedro (72, 82)
 *   也就是 FTC 的 +x 方向，在 Pedro 裡變成 +y 方向（轉了 90°）。
 *   場地中央 FTC (0, 0) 不管 θ 是多少都會變成 (72, 72)，所以上機決定 θ 時不能只擺在中央，
 *   要讓車子平移一段，看 Limelight 的位移方向（做法見 docs/HANDOFF.md 第 8 節）。
 *
 * 航向為什麼也要加 θ：座標軸轉了 θ，所有「從 +x 軸量起的角度」都跟著差 θ。
 * 加完要 normalize，否則 170° + 90° = 260° 會超出 (−180°, 180°]。
 */
public final class FieldTransform {
    private FieldTransform(){}

    public static Pose2d ftcToPedro(Pose2d ftc) {
        double theta = Math.toRadians(Constants.Field.FTC_TO_PEDRO_ROT_DEG);
        double cos = Math.cos(theta);
        double sin = Math.sin(theta);

        // 旋轉公式：x' = x·cos − y·sin，y' = x·sin + y·cos（把向量逆時針轉 θ）
        // 再加 72 把原點從場地中央搬到角落
        double x = ftc.x * cos - ftc.y * sin + Constants.Field.HALF_FIELD_IN;
        double y = ftc.x * sin + ftc.y * cos + Constants.Field.HALF_FIELD_IN;
        double heading = AngleMath.normalize(ftc.heading + theta);

        return new Pose2d(x, y, heading);
    }
}
