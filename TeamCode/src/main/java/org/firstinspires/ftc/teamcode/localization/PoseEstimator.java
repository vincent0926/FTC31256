package org.firstinspires.ftc.teamcode.localization;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.shooting.AngleMath;

/**
 * 全機器人唯一的位姿來源：Pedro 里程計 ＋ AprilTag 修正。
 * 其他程式讀位姿只透過這個類別；只有 DriveSubsystem（manual）和自動路線（follow）會用 getFollower() 下指令。
 *
 * ── 為什麼要融合兩種來源 ──
 *  - 里程計（Pedro 兩輪＋IMU）：每圈都有、很平滑、沒延遲，但輪子打滑、撞到東西的誤差會一直累積，越開越歪
 *  - 視覺（Limelight AprilTag）：誤差不會累積，但有延遲（約幾十毫秒）、有雜訊、看不到 tag 時就沒有
 *  兩個互補：平常用里程計，看到 tag 時用視覺把累積的誤差慢慢拉回來。
 *
 * ── 延遲補償（最容易搞錯的地方）──
 *   時間 →   t拍照 ─────────── 延遲 ─────────── t現在
 *   車子：    在 A 點 ──────── 繼續開 ────────→ 在 B 點
 *   視覺說：「t拍照 時你在 A'」（照片是那時拍的）
 *
 *   錯誤做法：拿 A' 跟現在的 B 比 → 會把延遲期間「真的有開過去的距離」誤當成誤差，車子越快錯越多
 *   正確做法：從 PoseHistory 找回 t拍照 時里程計以為的位置 A，偏差 = A' − A；
 *            這個偏差在延遲期間不會變，直接加到 B 上（PoseCorrector.correct）
 *
 * ── 為什麼不直接採用視覺的值 ──
 * 單筆視覺量測有雜訊，直接設進去位置會一跳一跳，砲台跟著抖。
 * 所以每次只修正偏差的一部分（POSITION_GAIN 0.2 = 修 20%），多筆量測下來平均掉雜訊。
 * 航向的增益更低（HEADING_GAIN）：IMU 的航向本來就很準，視覺算出來的航向反而比較吵。
 *
 * 規則：
 *  - follower 只在這裡的 periodic() 更新一次
 *  - 視覺量測要用「影格時間」從 PoseHistory 取出當時位姿，算修正量，再加到目前位姿
 *  - 通過 VisionGate 才採用；用 PoseCorrector 以增益混合，不直接硬設
 *
 * 依 Pedro core 3.0.2 實際 API（javap 確認）：
 *  - follower.pose() / velocity() / setPose(Pose)；velocity 的 vx、vy 是場地座標，omega 是 rad/s
 *  - follower.update() 在 IDLE 模式會呼叫 drivetrain.stop()，所以閒置時只更新 localizer，不碰輪子
 *  - TeleOp：DriveSubsystem 呼叫 follower.manual(...) 進入 MANUAL 模式，由這裡的 follower.update() 實際出力
 *    （manual() 只存指令，update() 才送到馬達，所以有一圈的延遲）
 *  - 底盤馬達與 IMU 只由 Pedro 管（pedro/Constants），DriveSubsystem 不再自己建馬達、不碰 IMU
 */
public class PoseEstimator extends SubsystemBase {

    /** 視覺來源：回傳最新一筆量測並清空；沒有新量測回傳 null */
    public interface VisionSource {
        VisionMeasurement pollLatest();
    }

    private final Telemetry telemetry;
    private final VisionSource vision;
    private final Follower follower;   // 由 pedro.Constants.create() 建立；理論上不會是 null，保留檢查以防萬一
    private final PoseHistory history = new PoseHistory(Constants.Vision.HISTORY_CAPACITY);
    private final VisionGate gate = new VisionGate(
            Constants.Vision.MAX_SPEED_IN_S,
            Constants.Vision.MAX_OMEGA_RAD_S,
            Constants.Vision.MIN_TAGS,
            Constants.Vision.MAX_DISTANCE_IN);

    private Pose2d pose = new Pose2d(
            Constants.Field.START_X, Constants.Field.START_Y, Constants.Field.START_HEADING);
    private double vx = 0, vy = 0, omega = 0;

    private long lastCorrectionNanos = 0;
    private boolean everCorrected = false;
    private int rejectedCount = 0;   // 被 gate 擋掉或太舊的量測數，給 telemetry 看

    public PoseEstimator(HardwareMap hardwareMap, Telemetry telemetry, VisionSource vision) {
        this.telemetry = telemetry;
        this.vision = vision;
        this.follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        if (follower != null) {
            follower.setPose(toPedro(pose));
        }
    }

    /** 給 DriveSubsystem（manual）與自動路線（follow）下指令用；不要在別處呼叫 update() */
    public Follower getFollower() { return follower; }

    public Pose2d getPose() { return pose; }

    /** 底盤速度（場地座標，英吋／秒） */
    public double getVxInPerSec() { return vx; }
    public double getVyInPerSec() { return vy; }
    public double getSpeedInPerSec() { return Math.hypot(vx, vy); }
    public double getOmegaRadPerSec() { return omega; }

    public void setPose(Pose2d newPose) {
        pose = newPose;
        if (follower != null) {
            follower.setPose(toPedro(newPose));
        }
        // 舊的歷史是舊座標下的位姿，留著會讓下一筆視覺修正算錯
        history.clear();
    }

    /** 距離上次視覺修正的秒數；從沒修正過回傳很大的值 */
    public double secondsSinceCorrection() {
        if (!everCorrected) return Double.MAX_VALUE;
        return (System.nanoTime() - lastCorrectionNanos) / 1e9;
    }

    @Override
    public void periodic() {
        long now = System.nanoTime();

        // 1. 更新里程計
        if (follower != null) {
            if (follower.idle()) {
                follower.localizer.update();   // 只算位置，不碰輪子
            } else {
                follower.update();             // 跑路徑／hold／manual 時才讓 follower 出力
            }
            pose = fromPedro(follower.pose());
            Velocity v = follower.velocity();
            vx = v.vx;
            vy = v.vy;
            omega = v.omega;
        }

        // 2. 記錄歷史
        history.add(now, pose);

        // 3. 視覺修正
        // vision 可以是 null（Limelight 還沒設定時，RobotContainer 先不建它）
        VisionMeasurement m = (vision != null) ? vision.pollLatest() : null;
        if (m != null) {
            if (gate.accept(m, getSpeedInPerSec(), omega)) {
                Pose2d atFrame = history.at(m.frameNanos);
                if (atFrame == null) {
                    rejectedCount++;   // 影格比歷史最舊的樣本還舊，延遲太大，丟掉
                } else {
                    applyCorrection(PoseCorrector.correct(
                            pose, atFrame, m.pose,
                            Constants.Vision.POSITION_GAIN, Constants.Vision.HEADING_GAIN), now);
                }
            } else {
                rejectedCount++;
            }
        }

        // 4. telemetry
        telemetry.addData("Pose", "x=%.1f y=%.1f h=%.1f°",
                pose.x, pose.y, Math.toDegrees(pose.heading));
        telemetry.addData("Vision 修正", everCorrected
                ? String.format("%.2f 秒前（拒絕 %d 筆）", secondsSinceCorrection(), rejectedCount)
                : String.format("尚未修正（拒絕 %d 筆）", rejectedCount));
        if (follower == null) {
            telemetry.addLine("⚠ Pedro Follower 尚未設定（pedro.Constants.create 回傳 null），位姿不會隨底盤移動");
        }
    }

    private void applyCorrection(Pose2d corrected, long now) {
        // 歷史樣本一起平移同樣的修正量，否則下一筆影格若拍在這次修正之前，
        // 會拿修正前的歷史去比，同一個誤差被修兩次
        history.shift(corrected.x - pose.x, corrected.y - pose.y,
                AngleMath.angleDiff(corrected.heading, pose.heading));

        pose = corrected;
        // 修正後的位姿要寫回 Pedro：不寫的話，下一圈 follower.pose() 又是沒修正的值，修正就白做了；
        // 跟路徑時 Pedro 也要用修正後的位置，路線才會準
        if (follower != null) {
            follower.setPose(toPedro(corrected));
        }
        lastCorrectionNanos = now;
        everCorrected = true;
    }

    private static Pose toPedro(Pose2d p) {
        return new Pose(p.x, p.y, p.heading);
    }

    private static Pose2d fromPedro(Pose p) {
        return new Pose2d(p.x(), p.y(), AngleMath.normalize(p.heading()));
    }
}
