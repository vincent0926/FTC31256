package org.firstinspires.ftc.teamcode.shooting;

/**
 * 角度與夾限工具（純 Java）
 */
public final class AngleMath {


    private AngleMath() {
    }

    /**
     * 轉到 (-π, π]
     */
    public static double normalize(double rad) {
        double r = rad % (2 * Math.PI);
        if (r <= -Math.PI) {
            r += 2 * Math.PI;   // 太小：加一圈
        } else if (r > Math.PI) {
            r -= 2 * Math.PI;   // 太大：減一圈
        }
        return r;
    }

    public static double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(v, max));
    }

    /**
     * 最短角度差 normalize(a − b)
     */
    public static double angleDiff(double a, double b) {
        return normalize(a - b);
    }
}
