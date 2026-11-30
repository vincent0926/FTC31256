package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.shooting.AngleMath;

/**
 * 近期位姿的環形緩衝（純 Java，不 import SDK）。
 * 用來把「影格拍攝當時」的位姿找回來，補償影像延遲（原理見 PoseEstimator 類別註解）。
 *
 * 環形緩衝：固定大小的陣列，寫滿就從頭覆蓋最舊的。每圈存一筆、不會一直變大，也不用 new 新陣列。
 * 容量 100、loop 約 10～20 ms → 大約可以回推 1～2 秒，比影像延遲長很多，夠用。
 *
 * 為什麼要插值：照片的拍攝時刻幾乎不會剛好落在某一圈上，通常夾在兩圈中間；
 * 依時間比例取兩圈之間的位姿，比直接拿最近的一圈準（車子快的時候差很多）。
 */
public class PoseHistory {

    private final long[] times;
    private final Pose2d[] poses;
    private int next = 0;   // 下一筆要寫入的位置
    private int size = 0;   // 目前存了幾筆

    public PoseHistory(int capacity) {
        if (capacity < 2) {
            throw new IllegalArgumentException("capacity 至少要 2 才能插值");
        }
        times = new long[capacity];
        poses = new Pose2d[capacity];
    }

    public void add(long tNanos, Pose2d pose) {
        times[next] = tNanos;
        poses[next] = pose;
        next = (next + 1) % times.length;   // 滿了就繞回去，覆蓋最舊的
        if (size < times.length) size++;
    }

    public void clear() {
        next = 0;
        size = 0;
    }

    /**
     * 所有樣本平移同一個量（視覺修正後呼叫，讓歷史和修正後的位姿在同一個座標下）。
     * 航向只做平移、不旋轉位置；修正量很小時這個近似夠用。
     */
    public void shift(double dx, double dy, double dHeading) {
        for (int i = 0; i < size; i++) {
            int k = index(i);
            Pose2d p = poses[k];
            poses[k] = new Pose2d(p.x + dx, p.y + dy, AngleMath.normalize(p.heading + dHeading));
        }
    }

    /** 第 i 舊的樣本在陣列中的位置（i = 0 是最舊，i = size − 1 是最新） */
    private int index(int i) {
        int oldest = (next - size + times.length) % times.length;
        return (oldest + i) % times.length;
    }

    /**
     * 回傳 tNanos 時刻的位姿：兩樣本間線性插值（航向要處理 ±180° 繞圈）。
     * 早於最舊樣本回傳 null；晚於最新樣本回傳最新樣本。
     */
    public Pose2d at(long tNanos) {
        if (size == 0) return null;

        int newest = index(size - 1);
        if (tNanos >= times[newest]) return poses[newest];
        if (tNanos < times[index(0)]) return null;

        // 從最新往回找，第一個時間 ≤ tNanos 的樣本就是區間左端
        // （影像延遲通常只有幾十毫秒，往回找幾步就到）
        for (int i = size - 2; i >= 0; i--) {
            int a = index(i);
            if (times[a] <= tNanos) {
                int b = index(i + 1);
                return interpolate(poses[a], poses[b],
                        (double) (tNanos - times[a]) / (times[b] - times[a]));
            }
        }
        return null;   // 走不到這裡：前面已排除早於最舊樣本的情況
    }

    private static Pose2d interpolate(Pose2d a, Pose2d b, double f) {
        double x = a.x + (b.x - a.x) * f;
        double y = a.y + (b.y - a.y) * f;
        // 航向走最短的那一邊：179° → −179° 只轉 2°
        double heading = AngleMath.normalize(a.heading + AngleMath.angleDiff(b.heading, a.heading) * f);
        return new Pose2d(x, y, heading);
    }
}
