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

    private double driverHeadingRad() {
        return poseEstimator.getPose().heading - headingOffsetRad;
    }
}
