package org.firstinspires.ftc.teamcode.localization;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;

/**
 * 全機器人唯一的位姿來源：Pedro 里程計 ＋ AprilTag 修正。
 * 其他程式不直接碰 Follower 或 Vision，只讀這個類別。
 *
 * 規則：
 *  - follower.update() 只在這裡的 periodic() 呼叫一次
 *  - 視覺量測要用「影格時間」從 PoseHistory 取出當時位姿，算修正量，再加到目前位姿
 *  - 通過 VisionGate 才採用；用 PoseCorrector 以增益混合，不直接硬設
 *
 * 寫之前先用 javap 確認實際 Pedro 版本的 Follower／Pose API，不要憑記憶。
 */
public class PoseEstimator extends SubsystemBase {

    /** 視覺來源：回傳最新一筆量測並清空；沒有新量測回傳 null */
    public interface VisionSource {
        VisionMeasurement pollLatest();
    }

    private final Telemetry telemetry;
    private final VisionSource vision;
    private final PoseHistory history = new PoseHistory(Constants.Vision.HISTORY_CAPACITY);
    private final VisionGate gate = new VisionGate(
            Constants.Vision.MAX_SPEED_IN_S,
            Constants.Vision.MAX_OMEGA_RAD_S,
            Constants.Vision.MIN_TAGS,
            Constants.Vision.MIN_DECISION_MARGIN,
            Constants.Vision.MAX_DISTANCE_IN);

    private Pose2d pose = new Pose2d(
            Constants.Field.START_X, Constants.Field.START_Y, Constants.Field.START_HEADING);

    public PoseEstimator(HardwareMap hardwareMap, Telemetry telemetry, VisionSource vision) {
        this.telemetry = telemetry;
        this.vision = vision;
        // TODO: follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        //       follower.setStartingPose(...)
    }

    public Pose2d getPose() { return pose; }

    /** 底盤速度（場地座標，英吋／秒） */
    public double getVxInPerSec() { return 0; }   // TODO: 來自 follower.getVelocity()
    public double getVyInPerSec() { return 0; }   // TODO
    public double getSpeedInPerSec() { return Math.hypot(getVxInPerSec(), getVyInPerSec()); }
    public double getOmegaRadPerSec() { return 0; }   // TODO: 來自 follower 的角速度

    public void setPose(Pose2d newPose) {
        // TODO: 同步設定 follower 與 history
        pose = newPose;
    }

    /** 距離上次視覺修正的秒數；從沒修正過回傳很大的值 */
    public double secondsSinceCorrection() { return Double.MAX_VALUE; }   // TODO

    @Override
    public void periodic() {
        // TODO:
        //  1. follower.update()，取得目前位姿 → pose
        //  2. history.add(System.nanoTime(), pose)
        //  3. m = vision.pollLatest()；非 null 且 gate.accept(...) → 取 history.at(m.frameNanos)；
        //     為 null 就丟棄，否則 PoseCorrector.correct(...) 並套用
        //  4. telemetry 輸出位姿與修正年齡
    }
}
