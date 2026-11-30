package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.localization.PoseEstimator;

/**
 * 麥克納姆底盤（場地座標駕駛）。
 * 不再自己擁有馬達和 IMU：底盤馬達、IMU 都由 Pedro 管（pedro/Constants），
 * 這裡只把搖桿轉成機器人座標的指令，交給 follower.manual(...)；實際出力在 PoseEstimator 的 follower.update()。
 * 航向用 PoseEstimator 的位姿，跟瞄準用的是同一個數字。
 * 舊版（SolversLib MecanumDrive＋自己的 IMU）備份在 TeamCode/_backup_before_refactor/。
 *
 * Pedro 的正方向（看 Mecanum 原始碼確認）：forward 正 = 往前、strafe 正 = 往左、turn 正 = 逆時針。
 * 我們的輸入（全鏈統一）：strafe 正 = 往右、forward 正 = 往前、turn 正 = 往右轉（順時針），所以 strafe、turn 要變號。
 */
public class DriveSubsystem extends SubsystemBase {

    private final Telemetry telemetry;
    private final PoseEstimator poseEstimator;

    private double speedScale = 1.0;
    /** 駕駛的「前方」對應的機器人航向（弧度）。按 Start 時設成目前航向，不去碰 IMU */
    private double headingOffsetRad;

    public DriveSubsystem(PoseEstimator poseEstimator, Telemetry telemetry) {
        this.poseEstimator = poseEstimator;
        this.telemetry = telemetry;
        headingOffsetRad = poseEstimator.getPose().heading;   // 開機時車頭方向 = 駕駛前方
    }

    /** 駕駛座標的航向（度）：0 = 上次按 Start 時的車頭方向 */
    public double getHeadingDeg() {
        return Math.toDegrees(driverHeadingRad());
    }

    /**
     * 場地座標駕駛。
     * @param strafe  往右為正
     * @param forward 往前為正
     * @param turn    往右轉（順時針）為正
     */
    public void drive(double strafe, double forward, double turn) {
        Follower follower = poseEstimator.getFollower();
        if (follower == null) return;

        // 1. 換成數學慣用的方向：x = 前、y = 左、逆時針為正
        double fieldForward = forward * speedScale;
        double fieldLeft = -strafe * speedScale;
        double turnCcw = -turn * speedScale;

        // 2. 從駕駛座標旋轉到機器人座標（轉 −航向）
        //    搖桿說的是「往駕駛的前方走」，但輪子只聽得懂「往車子自己的前方走」。
        //    車頭相對駕駛前方轉了 h，所以把搖桿向量反向轉 h，就得到車子自己座標下的方向。
        //    旋轉 −h 的公式：x' = x·cos h + y·sin h，y' = −x·sin h + y·cos h
        //
        //    算一次看看：車頭朝駕駛的左邊（h = +90°，cos = 0、sin = 1），搖桿往前推（fieldForward = 1）
        //      robotForward = 1·0 + 0·1 = 0，robotLeft = −1·1 + 0·0 = −1
        //      → 車子往「自己的右邊」走；車頭朝左時，車子的右邊剛好就是駕駛的前方 ✔
        //    旋轉（turn）不用轉換：原地轉的方向跟座標系無關
        double h = driverHeadingRad();
        double cos = Math.cos(h);
        double sin = Math.sin(h);
        double robotForward = fieldForward * cos + fieldLeft * sin;
        double robotLeft = -fieldForward * sin + fieldLeft * cos;

        // 3. Pedro 參數順序是 forward, strafe(左), turn(逆時針)
        follower.manual(robotForward, robotLeft, turnCcw);
    }

    /** 目前車頭方向當成駕駛的前方；只記偏移量，不 resetYaw（IMU 是 Pedro 在用） */
    public void resetHeading() {
        headingOffsetRad = poseEstimator.getPose().heading;
    }

    public void stop() {
        Follower follower = poseEstimator.getFollower();
        if (follower != null) follower.manual(0, 0, 0);
    }

    public void setSpeedScale(double scale) {
        speedScale = scale;
    }

    /**
     * 駕駛座標的航向 = 場地航向 − 偏移量。
     * 場地航向的 0 是 Pedro 的 +x 軸，不一定是駕駛的前方；
     * 減掉「按 Start 那一刻的航向」，就變成「相對駕駛前方轉了多少」。
     * 這裡不用 normalize：只拿去算 cos、sin，差幾圈結果都一樣。
     */
    private double driverHeadingRad() {
        return poseEstimator.getPose().heading - headingOffsetRad;
    }
}
