package org.firstinspires.ftc.teamcode.Subsystem.Drive;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants.DriveConstants;

/**
 * 麥克納姆輪驅動子系統 (Drive Subsystem)
 * 依照 IO 架構設計，負責運動學計算、坐標轉換與狀態管理，不直接操作實體硬體 API。
 */
public class DriveSubsystem {

    private final DriveIO io;
    private final DriveIO.DriveIOInputs inputs = new DriveIO.DriveIOInputs();

    private boolean isFieldCentric = true;
    private boolean isSlowMode = false;
    private double speedMultiplier = DriveConstants.DEFAULT_MAX_SPEED;

    /**
     * 建構子系統並傳入指定的 IO 實作 (Hardware 或 Sim)
     * @param io DriveIO 實作物件
     */
    public DriveSubsystem(DriveIO io) {
        this.io = io;
    }

    /**
     * 週期性更新方法 (應在 OpMode 每個迴圈中呼叫)
     * 更新感測器數據並維持內部狀態
     */
    public void periodic() {
        io.updateInputs(inputs);
    }

    /**
     * 綜合驅動方法：依照目前模式自動切換場地導向或機器人導向
     * @param forward 前進/後退速度 (-1.0 ~ 1.0，正值為前進)
     * @param strafe  左右橫移速度 (-1.0 ~ 1.0，正值為右移)
     * @param rotate  自轉轉向速度 (-1.0 ~ 1.0，正值為順時針右轉)
     */
    public void drive(double forward, double strafe, double rotate) {
        if (isFieldCentric) {
            driveFieldCentric(forward, strafe, rotate);
        } else {
            driveRobotCentric(forward, strafe, rotate);
        }
    }

    /**
     * 機器人導向驅動 (Robot-Centric Drive)
     * 依據機器人本體坐標系進行麥克納姆輪運動學計算
     *
     * @param forward 前進/後退 (-1.0 ~ 1.0)
     * @param strafe  左右橫移 (-1.0 ~ 1.0)
     * @param rotate  順時針自轉 (-1.0 ~ 1.0)
     */
    public void driveRobotCentric(double forward, double strafe, double rotate) {
        // 麥克納姆輪標準運動學分解公式
        double fl = forward + strafe + rotate;
        double fr = forward - strafe - rotate;
        double bl = forward - strafe + rotate;
        double br = forward + strafe - rotate;

        // 計算最大馬達功率值以進行等比例正規化 (Normalization)
        // 確保任何向量疊加都不會被強行截斷 (Clipping)，保持轉向與行進方向比例不失真
        double maxPower = Math.max(1.0, Math.max(Math.abs(fl),
                Math.max(Math.abs(fr), Math.max(Math.abs(bl), Math.abs(br)))));

        double currentScale = isSlowMode ? DriveConstants.SLOW_MODE_SPEED : speedMultiplier;

        double flNormalized = (fl / maxPower) * currentScale;
        double frNormalized = (fr / maxPower) * currentScale;
        double blNormalized = (bl / maxPower) * currentScale;
        double brNormalized = (br / maxPower) * currentScale;

        io.setWheelPowers(flNormalized, frNormalized, blNormalized, brNormalized);
    }

    /**
     * 場地導向驅動 (Field-Centric Drive)
     * 根據機器人陀螺儀航向角進行 2D 坐標系旋轉變換
     *
     * @param forward 場地前進/後退 (-1.0 ~ 1.0)
     * @param strafe  場地左右橫移 (-1.0 ~ 1.0)
     * @param rotate  自轉速度 (-1.0 ~ 1.0)
     */
    public void driveFieldCentric(double forward, double strafe, double rotate) {
        // 套用麥克納姆輪橫向滾子滑移補償 (提高側移響應精度)
        double compensatedStrafe = strafe * DriveConstants.STRAFE_SLIP_FACTOR;

        // 讀取當前機器人陀螺儀航向角 (Radians)
        double botHeading = inputs.yawRadians;

        // 2D 坐標系旋轉變換 (將場地坐標轉換至機器人本地坐標系)
        double rotStrafe = compensatedStrafe * Math.cos(-botHeading) - forward * Math.sin(-botHeading);
        double rotForward = compensatedStrafe * Math.sin(-botHeading) + forward * Math.cos(-botHeading);

        driveRobotCentric(rotForward, rotStrafe, rotate);
    }

    /**
     * 重設陀螺儀 Yaw 航向為 0 度
     */
    public void resetHeading() {
        io.resetHeading();
    }

    /**
     * 校正陀螺儀指定初始航向 (Degrees)
     */
    public void setHeading(double headingDeg) {
        io.setHeading(headingDeg);
    }

    /**
     * 停止所有馬達
     */
    public void stop() {
        io.stop();
    }

    /**
     * 設定零功率煞車模式 (BRAKE / FLOAT)
     */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        io.setZeroPowerBehavior(behavior);
    }

    /**
     * 設定或切換場地導向模式
     */
    public void setFieldCentric(boolean fieldCentric) {
        this.isFieldCentric = fieldCentric;
    }

    public boolean isFieldCentric() {
        return isFieldCentric;
    }

    public void toggleFieldCentric() {
        this.isFieldCentric = !this.isFieldCentric;
    }

    /**
     * 設定或切換微調慢速模式 (Slow Mode)
     */
    public void setSlowMode(boolean slowMode) {
        this.isSlowMode = slowMode;
    }

    public boolean isSlowMode() {
        return isSlowMode;
    }

    public void toggleSlowMode() {
        this.isSlowMode = !this.isSlowMode;
    }

    /**
     * 設定自訂最大速度乘數 (0.0 ~ 1.0)
     */
    public void setSpeedMultiplier(double multiplier) {
        this.speedMultiplier = Math.max(0.0, Math.min(1.0, multiplier));
    }

    public double getSpeedMultiplier() {
        return speedMultiplier;
    }

    /**
     * 獲取當前硬體/感測器輸入快照
     */
    public DriveIO.DriveIOInputs getInputs() {
        return inputs;
    }

    /**
     * 獲取當前航向角 (Degrees: -180 ~ 180)
     */
    public double getHeadingDegrees() {
        return inputs.yawDegrees;
    }

    /**
     * 獲取當前航向角 (Radians: -π ~ π)
     */
    public double getHeadingRadians() {
        return inputs.yawRadians;
    }
}
