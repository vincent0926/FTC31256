package org.firstinspires.ftc.teamcode.localization;

/**
 * 決定一筆視覺量測能不能採用（純 Java）：速度太快、轉太快、tag 太少、距離太遠都不採用。
 *
 * 為什麼要擋：一筆錯的量測會把位姿拉歪，砲台就瞄錯；寧可少用幾筆，也不要用到爛的。
 *  - tag 太少：只看到一個 tag 時，角度稍微算錯，位置就會差很多
 *  - 距離太遠：tag 在畫面上很小，幾個像素的誤差就變成好幾英吋
 *  - 開太快、轉太快：照片會糊；而且延遲估計只要差一點點，乘上高速就變成很大的位置誤差。
 *    轉動特別敏感：車子轉一點點，遠方 tag 在畫面上就移很多
 * 門檻都在 Constants.Vision，需上機實測。
 */
public class VisionGate {

    private final double maxSpeedInPerSec;
    private final double maxOmegaRadPerSec;
    private final int minTags;
    private final double maxDistanceIn;

    public VisionGate(double maxSpeedInPerSec, double maxOmegaRadPerSec,
                      int minTags, double maxDistanceIn) {
        this.maxSpeedInPerSec = maxSpeedInPerSec;
        this.maxOmegaRadPerSec = maxOmegaRadPerSec;
        this.minTags = minTags;
        this.maxDistanceIn = maxDistanceIn;
    }

    public boolean accept(VisionMeasurement m, double speedInPerSec, double omegaRadPerSec) {
        if (m == null || m.pose == null) return false;
        if (m.tagCount < minTags) return false;
        if (m.avgDistanceIn > maxDistanceIn) return false;
        if (Math.abs(speedInPerSec) > maxSpeedInPerSec) return false;     // 動太快：影像糊、延遲誤差大
        if (Math.abs(omegaRadPerSec) > maxOmegaRadPerSec) return false;   // 轉太快：航向誤差特別大
        // NaN 不會讓上面任何一個比較成立，要另外擋
        return !(Double.isNaN(m.pose.x) || Double.isNaN(m.pose.y) || Double.isNaN(m.pose.heading));
    }
}
