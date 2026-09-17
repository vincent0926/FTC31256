package org.firstinspires.ftc.teamcode.Constants;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * 麥克納姆輪底盤常數配置
 */
public final class DriveConstants {

    private DriveConstants() {
        // 防止實例化
    }

    // ==========================================
    // HardwareMap 裝置名稱配置
    // ==========================================
    public static final String LEFT_FRONT_MOTOR_NAME = "leftFront";
    public static final String RIGHT_FRONT_MOTOR_NAME = "rightFront";
    public static final String LEFT_REAR_MOTOR_NAME = "leftRear";
    public static final String RIGHT_REAR_MOTOR_NAME = "rightRear";
    public static final String IMU_NAME = "imu";

    // ==========================================
    // 馬達方向配置 (依底盤齒輪結構可能需要調整)
    // 通常左側馬達設為 REVERSE，右側馬達設為 FORWARD
    // ==========================================
    public static final DcMotorSimple.Direction LEFT_FRONT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction LEFT_REAR_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction RIGHT_FRONT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction RIGHT_REAR_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // ==========================================
    // 馬達煞車模式與編碼器模式
    // ==========================================
    public static final DcMotor.ZeroPowerBehavior DEFAULT_ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;
    public static final boolean USE_RUN_USING_ENCODER = true;

    // ==========================================
    // Control Hub / Expansion Hub IMU 陀螺儀朝向
    // ==========================================
    public static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_FACING_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static final RevHubOrientationOnRobot.UsbFacingDirection USB_FACING_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // ==========================================
    // 物理與運動學參數
    // ==========================================
    /** GoBILDA 312 RPM (19.2:1) 馬達預設編碼器 Ticks */
    public static final double TICKS_PER_REV = 537.7;
    /** 麥克納姆輪直徑 (公尺)，96mm = 0.096m */
    public static final double WHEEL_DIAMETER_METERS = 0.096;
    /** 傳動齒比 (驅動輪 / 馬達軸) */
    public static final double GEAR_RATIO = 1.0;
    /** 麥克納姆輪橫向橫移 (Strafe) 滾子滑移補償係數 (通常在 1.1 左右) */
    public static final double STRAFE_SLIP_FACTOR = 1.1;

    // ==========================================
    // 操作與驅動倍率限制
    // ==========================================
    public static final double DEFAULT_MAX_SPEED = 1.0;
    public static final double SLOW_MODE_SPEED = 0.4;
    public static final double JOYSTICK_DEADBAND = 0.05;
}
