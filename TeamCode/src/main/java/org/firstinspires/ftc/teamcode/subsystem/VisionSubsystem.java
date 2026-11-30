package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.localization.FieldTransform;
import org.firstinspires.ftc.teamcode.localization.Pose2d;
import org.firstinspires.ftc.teamcode.localization.PoseEstimator;
import org.firstinspires.ftc.teamcode.localization.VisionMeasurement;

/**
 * Limelight 3A AprilTag 定位（MegaTag botpose）。periodic() 只讀最新結果、不等待。
 * 收的條件：結果有效、至少看到 1 個 tag、延遲 ≤ Constants.Vision.MAX_STALENESS_MS；
 * 用 Control Hub 時間戳去重，同一影格只存一次。PoseEstimator 用 pollLatest() 取走。
 * pollLatest() 回傳前會用 FieldTransform 把 FTC／Limelight 座標轉成 Pedro 座標（旋轉角 FTC_TO_PEDRO_ROT_DEG 需上機確認）。
 *
 * ── Limelight 怎麼算出車子位置（botpose）──
 * 場上每個 AprilTag 的位置都是已知的（場地地圖，在 Limelight 網頁設定）。
 * 鏡頭看到 tag 後，從 tag 在畫面上的大小、變形，算出「鏡頭相對 tag 在哪」；
 * 再用「tag 在場上的位置」和「鏡頭裝在車上的位置」（也在網頁設定）反推，得到車子中心在場上的位置。
 * 看到越多 tag、離得越近，結果越準，所以 VisionGate 會檢查 tag 數和平均距離。
 *
 * ── 為什麼不在 periodic() 等結果 ──
 * Limelight 在自己的處理器上算，結果透過 USB 網路送過來；Control Hub 只是去拿「最新的一筆」。
 * 這裡絕不等待、不阻塞，所以視覺不會拖慢 loop。代價是結果有延遲，由 PoseEstimator 用 PoseHistory 補償。
 */
public class VisionSubsystem extends SubsystemBase implements PoseEstimator.VisionSource {

    private final Telemetry telemetry;
    private final Limelight3A limelight;

    private LLResult latest;          // 最新一筆「還沒被取走」的有效結果
    private long lastStampNanos;      // 上一筆已處理的結果的時間

    public VisionSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        limelight = hardwareMap.get(Limelight3A.class, Constants.Vision.LIMELIGHT);
        limelight.pipelineSwitch(Constants.Vision.PIPELINE);
        limelight.start();
    }

    /**
     * 啟用／停用鏡頭處理（保留彈性：loop time 太高時可關掉）
     */
    public void setEnabled(boolean enabled) {
        if (enabled) {
            limelight.start();
        } else {
            limelight.pause();
            latest = null;
        }
    }

    public boolean isEnabled() {
        return limelight.isRunning();
    }

    /**
     * 回傳最新一筆量測並清空；沒有新量測回傳 null；同一影格不重複回傳
     */
    @Override
    public VisionMeasurement pollLatest() {
        if (latest == null) return null;        // 沒有新結果

        LLResult r = latest;
        latest = null;                          // 取走就清空，同一影格不會回傳兩次

        Pose3D p = r.getBotpose();
        double x = p.getPosition().toUnit(DistanceUnit.INCH).x;
        double y = p.getPosition().toUnit(DistanceUnit.INCH).y;
        double yaw = p.getOrientation().getYaw(AngleUnit.RADIANS);

        // 推算「這張照片是多久以前拍的」（三段都是毫秒，× 1e6 換成奈秒）：
        //   captureLatency   曝光到開始處理
        //   targetingLatency 影像處理、找 tag、算 botpose
        //   staleness        結果送到 Control Hub 之後，到現在又過了多久
        //   拍照時刻 = 現在 − 三段加總
        // 一定要用 System.nanoTime() 當基準：PoseHistory 存的時間是 nanoTime。
        // getControlHubTimeStampNanos() 其實是 currentTimeMillis × 1e6，跟 nanoTime 起點不同，不能拿來相減
        long frameNanos = System.nanoTime()
                - (long) ((r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency()) * 1e6);

        // Limelight 給的是 FTC 座標（原點在場地中央），轉成 Pedro 座標（原點在角落）才能跟里程計比
        Pose2d pedroPose = FieldTransform.ftcToPedro(new Pose2d(x, y, yaw));

        return new VisionMeasurement(pedroPose, frameNanos,
                r.getBotposeTagCount(), DistanceUnit.METER.toInches(r.getBotposeAvgDist()));
    }

    @Override
    public void periodic() {

        if (!isEnabled()) return;

        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()
                && result.getBotposeTagCount() > 0
                && result.getStaleness() <= Constants.Vision.MAX_STALENESS_MS) {
            Pose3D botpose = result.getBotpose();
            long stamp = result.getControlHubTimeStampNanos();
            telemetry.addData("LL x (m)", botpose.getPosition().x);
            telemetry.addData("LL y (m)", botpose.getPosition().y);
            // 去重：loop（約 10～20 ms）比 Limelight 出結果快，連續幾圈可能拿到同一張照片的結果。
            // 同一張照片修正兩次，等於同一個誤差被修兩倍，所以時間戳一樣就不收
            if (stamp != lastStampNanos) {
                latest = result;
                lastStampNanos = stamp;
            }
        } else {
            telemetry.addData("LL", "沒看到 tag");
        }

    }
}
