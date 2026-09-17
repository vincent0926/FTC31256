package org.firstinspires.ftc.teamcode.Util;

/**
 * 驅動輔助與數學處理工具類別
 */
public final class DriveUtil {

    private DriveUtil() {
        // 防止實例化
    }

    /**
     * 應用搖桿死區 (Deadband)，避免微小漂移造成馬達抖動
     *
     * @param value 原始輸入值 (-1.0 ~ 1.0)
     * @param deadband 死區範圍 (例如 0.05)
     * @return 經死區處理後的平滑數值
     */
    public static double applyDeadband(double value, double deadband) {
        if (Math.abs(value) < deadband) {
            return 0.0;
        }
        // 線性縮放以消除死區邊界的跳躍感
        return Math.signum(value) * ((Math.abs(value) - deadband) / (1.0 - deadband));
    }

    /**
     * 套用三次曲線 (Cubic Curve) 使搖桿在微動時更加細膩平滑
     *
     * @param input 輸入值 (-1.0 ~ 1.0)
     * @param weight 三次權重 (0.0 為完全線性，1.0 為完全立方)
     * @return 調整後的驅動值
     */
    public static double applyCurve(double input, double weight) {
        return (1.0 - weight) * input + weight * Math.pow(input, 3);
    }
}
