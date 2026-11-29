package org.firstinspires.ftc.teamcode.util;

/**
 * 量測 loop 間隔（純 Java）：最近 100 次的平均與最大值（毫秒）。
 * 尚未實作、目前沒有人使用；MecanumTeleOp 改用 ElapsedTime 顯示每圈時間。
 */
public class LoopTimer {

    /** 每個 loop 呼叫一次，nowNanos 通常是 System.nanoTime()；第一次呼叫不產生間隔 */
    public void tick(long nowNanos) {
        // TODO
    }

    public double avgMs() { return 0; }   // TODO
    public double maxMs() { return 0; }   // TODO

    public void reset() {
        // TODO
    }
}
