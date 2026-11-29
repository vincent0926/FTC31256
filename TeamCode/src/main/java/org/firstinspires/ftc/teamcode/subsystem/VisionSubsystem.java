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
            if (stamp != lastStampNanos) {
                latest = result;
                lastStampNanos = stamp;
            }
        } else {
            telemetry.addData("LL", "沒看到 tag");
        }

    }
}
