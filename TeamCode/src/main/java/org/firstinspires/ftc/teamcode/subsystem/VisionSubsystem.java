package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.localization.PoseEstimator;
import org.firstinspires.ftc.teamcode.localization.VisionMeasurement;

/**
 * AprilTag 視覺（一顆固定在底盤的鏡頭）。
 * 原則：periodic() 只讀「最新已算好的結果」，絕對不等待影像處理。
 * 建議設定：640x480 以下、MJPEG、關閉 LiveView（比賽時）。
 * 輸出的位姿要先轉成 Pedro 座標；沒有偵測或鏡頭出問題時回傳「無量測」，不丟例外。
 */
public class VisionSubsystem extends SubsystemBase implements PoseEstimator.VisionSource {

    private final Telemetry telemetry;
    private final Limelight3A limelight;

    private LLResult latest;          // 最新一筆「還沒被取走」的有效結果
    private long lastStampNanos;      // 上一筆已處理的結果的時間

    public VisionSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        limelight = hardwareMap.get(Limelight3A.class, "limelight-ftc");
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    /**
     * 啟用／停用鏡頭處理（保留彈性：loop time 太高時可關掉）
     */
    public void setEnabled(boolean enabled) { /* TODO */ }

    public boolean isEnabled() {
        return false;
    }   // TODO

    /**
     * 回傳最新一筆量測並清空；沒有新量測回傳 null；同一影格不重複回傳
     */
    @Override
    public VisionMeasurement pollLatest() {
        // TODO
        return null;
    }

    @Override
    public void periodic() {

        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            Pose3D botpose = result.getBotpose();
            long stamp = result.getControlHubTimeStampNanos();
            telemetry.addData("LL x", botpose.getPosition().x);
            telemetry.addData("LL y", botpose.getPosition().y);
            if (stamp != lastStampNanos) {
                latest = result;
                lastStampNanos = stamp;
            }
        } else {
            telemetry.addData("LL", "沒看到 tag");
        }

    }
}
