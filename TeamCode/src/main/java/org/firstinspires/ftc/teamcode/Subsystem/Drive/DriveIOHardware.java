package org.firstinspires.ftc.teamcode.Subsystem.Drive;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.Constants.DriveConstants;

/**
 * 實際 FTC 機器人硬體層實作 (DriveIO Hardware Implementation)
 * 透過 HardwareMap 封裝 Control Hub / Expansion Hub 的 DcMotorEx 與 IMU。
 */
public class DriveIOHardware implements DriveIO {

    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;
    private final IMU imu;

    private double headingOffsetDeg = 0.0;

    /**
     * 建構函式，使用 DriveConstants 的預設裝置名稱初始化
     * @param hardwareMap FTC 硬體對應表
     */
    public DriveIOHardware(HardwareMap hardwareMap) {
        this(
                hardwareMap,
                DriveConstants.LEFT_FRONT_MOTOR_NAME,
                DriveConstants.RIGHT_FRONT_MOTOR_NAME,
                DriveConstants.LEFT_REAR_MOTOR_NAME,
                DriveConstants.RIGHT_REAR_MOTOR_NAME,
                DriveConstants.IMU_NAME
        );
    }

    /**
     * 自訂名稱建構函式，方便不同機器人配置微調
     */
    public DriveIOHardware(
            HardwareMap hardwareMap,
            String flName,
            String frName,
            String blName,
            String brName,
            String imuName
    ) {
        // 初始化四顆驅動馬達
        frontLeft = hardwareMap.get(DcMotorEx.class, flName);
        frontRight = hardwareMap.get(DcMotorEx.class, frName);
        backLeft = hardwareMap.get(DcMotorEx.class, blName);
        backRight = hardwareMap.get(DcMotorEx.class, brName);

        // 設定馬達旋轉方向
        frontLeft.setDirection(DriveConstants.LEFT_FRONT_DIRECTION);
        backLeft.setDirection(DriveConstants.LEFT_REAR_DIRECTION);
        frontRight.setDirection(DriveConstants.RIGHT_FRONT_DIRECTION);
        backRight.setDirection(DriveConstants.RIGHT_REAR_DIRECTION);

        // 設定煞車模式
        setZeroPowerBehavior(DriveConstants.DEFAULT_ZERO_POWER_BEHAVIOR);

        // 設定運轉模式 (RUN_USING_ENCODER 或 RUN_WITHOUT_ENCODER)
        DcMotor.RunMode runMode = DriveConstants.USE_RUN_USING_ENCODER
                ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER;

        frontLeft.setMode(runMode);
        frontRight.setMode(runMode);
        backLeft.setMode(runMode);
        backRight.setMode(runMode);

        // 初始化 IMU 陀螺儀
        imu = hardwareMap.get(IMU.class, imuName);
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                DriveConstants.LOGO_FACING_DIRECTION,
                DriveConstants.USB_FACING_DIRECTION
        );
        imu.initialize(new IMU.Parameters(orientation));
    }

    @Override
    public void updateInputs(DriveIOInputs inputs) {
        // 讀取編碼器原始 Ticks
        inputs.flPositionTicks = frontLeft.getCurrentPosition();
        inputs.frPositionTicks = frontRight.getCurrentPosition();
        inputs.blPositionTicks = backLeft.getCurrentPosition();
        inputs.brPositionTicks = backRight.getCurrentPosition();

        // 轉換為輪子旋轉角度 (Radians)
        inputs.flPositionRad = ticksToRadians(inputs.flPositionTicks);
        inputs.frPositionRad = ticksToRadians(inputs.frPositionTicks);
        inputs.blPositionRad = ticksToRadians(inputs.blPositionTicks);
        inputs.brPositionRad = ticksToRadians(inputs.brPositionTicks);

        // 讀取角速度 (rad/s)
        inputs.flVelocityRadPerSec = ticksToRadians(frontLeft.getVelocity());
        inputs.frVelocityRadPerSec = ticksToRadians(frontRight.getVelocity());
        inputs.blVelocityRadPerSec = ticksToRadians(backLeft.getVelocity());
        inputs.brVelocityRadPerSec = ticksToRadians(backRight.getVelocity());

        // 讀取當前施加功率
        inputs.flAppliedPower = frontLeft.getPower();
        inputs.frAppliedPower = frontRight.getPower();
        inputs.blAppliedPower = backLeft.getPower();
        inputs.brAppliedPower = backRight.getPower();

        // 讀取陀螺儀姿態與角速度
        try {
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            double rawYaw = angles.getYaw(AngleUnit.DEGREES);
            inputs.yawDegrees = AngleUnit.normalizeDegrees(rawYaw - headingOffsetDeg);
            inputs.yawRadians = Math.toRadians(inputs.yawDegrees);
            inputs.pitchDegrees = angles.getPitch(AngleUnit.DEGREES);
            inputs.rollDegrees = angles.getRoll(AngleUnit.DEGREES);

            AngularVelocity angularVelocity = imu.getRobotAngularVelocity(AngleUnit.DEGREES);
            inputs.yawVelocityDegPerSec = angularVelocity.zRotationRate;
            inputs.imuConnected = true;
        } catch (Exception e) {
            inputs.imuConnected = false;
        }
    }

    @Override
    public void setWheelPowers(double fl, double fr, double bl, double br) {
        frontLeft.setPower(fl);
        frontRight.setPower(fr);
        backLeft.setPower(bl);
        backRight.setPower(br);
    }

    @Override
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        frontLeft.setZeroPowerBehavior(behavior);
        frontRight.setZeroPowerBehavior(behavior);
        backLeft.setZeroPowerBehavior(behavior);
        backRight.setZeroPowerBehavior(behavior);
    }

    @Override
    public void resetHeading() {
        try {
            imu.resetYaw();
        } catch (Exception ignored) {}
        headingOffsetDeg = 0.0;
    }

    @Override
    public void setHeading(double headingDeg) {
        try {
            double currentYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            headingOffsetDeg = currentYaw - headingDeg;
        } catch (Exception ignored) {}
    }

    private double ticksToRadians(double ticks) {
        return (ticks / DriveConstants.TICKS_PER_REV) * (2.0 * Math.PI);
    }
}
