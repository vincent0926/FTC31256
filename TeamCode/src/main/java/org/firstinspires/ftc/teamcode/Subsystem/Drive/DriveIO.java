package org.firstinspires.ftc.teamcode.Subsystem.Drive;

import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * 麥克納姆輪驅動硬體抽象層介面 (Drive IO Layer)
 * 依照 IO 架構設計，將硬體存取（Sensors & Actuators）與控制邏輯解耦。
 */
public interface DriveIO {

    /**
     * 感測器與硬體狀態資料載體 (Inputs Container)
     */
    class DriveIOInputs {
        // 輪子編碼器位置 (Ticks)
        public double flPositionTicks = 0.0;
        public double frPositionTicks = 0.0;
        public double blPositionTicks = 0.0;
        public double brPositionTicks = 0.0;

        // 輪子編碼器位置 (轉換為弧度 Radians)
        public double flPositionRad = 0.0;
        public double frPositionRad = 0.0;
        public double blPositionRad = 0.0;
        public double brPositionRad = 0.0;

        // 輪子角速度 (rad/s)
        public double flVelocityRadPerSec = 0.0;
        public double frVelocityRadPerSec = 0.0;
        public double blVelocityRadPerSec = 0.0;
        public double brVelocityRadPerSec = 0.0;

        // 實際施加於馬達的功率 (-1.0 ~ 1.0)
        public double flAppliedPower = 0.0;
        public double frAppliedPower = 0.0;
        public double blAppliedPower = 0.0;
        public double brAppliedPower = 0.0;

        // 陀螺儀 (IMU) 角度資訊
        public double yawDegrees = 0.0;
        public double yawRadians = 0.0;
        public double pitchDegrees = 0.0;
        public double rollDegrees = 0.0;

        // 陀螺儀角速度 (deg/s)
        public double yawVelocityDegPerSec = 0.0;

        // IMU 連線狀態
        public boolean imuConnected = false;
    }

    /**
     * 讀取並更新感測器資料至 inputs 容器中
     * @param inputs 欲寫入的輸入資料容器
     */
    default void updateInputs(DriveIOInputs inputs) {}

    /**
     * 設定四顆麥克納姆輪的馬達功率
     * @param fl 左前輪功率 (-1.0 ~ 1.0)
     * @param fr 右前輪功率 (-1.0 ~ 1.0)
     * @param bl 左後輪功率 (-1.0 ~ 1.0)
     * @param br 右後輪功率 (-1.0 ~ 1.0)
     */
    default void setWheelPowers(double fl, double fr, double bl, double br) {}

    /**
     * 設定馬達零功率行為 (BRAKE / FLOAT)
     * @param behavior 零功率行為
     */
    default void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {}

    /**
     * 重設陀螺儀 Yaw 航向角度為 0
     */
    default void resetHeading() {}

    /**
     * 設定陀螺儀 Yaw 航向目標或補償基準 (Degrees)
     * @param headingDeg 角度 (度)
     */
    default void setHeading(double headingDeg) {}

    /**
     * 停止所有馬達輸出 (功率歸零)
     */
    default void stop() {
        setWheelPowers(0.0, 0.0, 0.0, 0.0);
    }
}
