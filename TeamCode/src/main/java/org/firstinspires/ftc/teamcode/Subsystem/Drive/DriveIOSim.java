package org.firstinspires.ftc.teamcode.Subsystem.Drive;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants.DriveConstants;

/**
 * 離線/模擬驅動實作 (DriveIO Simulation Implementation)
 * 供單元測試或無硬體情況下進行邏輯驗證與運動模擬。
 */
public class DriveIOSim implements DriveIO {

    private double flPower = 0.0;
    private double frPower = 0.0;
    private double blPower = 0.0;
    private double brPower = 0.0;

    private double flPosRad = 0.0;
    private double frPosRad = 0.0;
    private double blPosRad = 0.0;
    private double brPosRad = 0.0;

    private double yawDeg = 0.0;
    private long lastTimeNano = 0;

    // 模擬最大角速度 (rad/s) 與最大轉向速度 (deg/s)
    private static final double MAX_WHEEL_VELOCITY_RAD_PER_SEC = 25.0;
    private static final double MAX_ANGULAR_VELOCITY_DEG_PER_SEC = 180.0;

    public DriveIOSim() {
        lastTimeNano = System.nanoTime();
    }

    @Override
    public void updateInputs(DriveIOInputs inputs) {
        long now = System.nanoTime();
        double dt = (lastTimeNano == 0) ? 0.02 : (now - lastTimeNano) / 1e9;
        lastTimeNano = now;

        // 限制 dt 避免異常跳躍
        if (dt > 0.1) dt = 0.02;

        // 模擬各輪速度與位置積分
        inputs.flVelocityRadPerSec = flPower * MAX_WHEEL_VELOCITY_RAD_PER_SEC;
        inputs.frVelocityRadPerSec = frPower * MAX_WHEEL_VELOCITY_RAD_PER_SEC;
        inputs.blVelocityRadPerSec = blPower * MAX_WHEEL_VELOCITY_RAD_PER_SEC;
        inputs.brVelocityRadPerSec = brPower * MAX_WHEEL_VELOCITY_RAD_PER_SEC;

        flPosRad += inputs.flVelocityRadPerSec * dt;
        frPosRad += inputs.frVelocityRadPerSec * dt;
        blPosRad += inputs.blVelocityRadPerSec * dt;
        brPosRad += inputs.brVelocityRadPerSec * dt;

        inputs.flPositionRad = flPosRad;
        inputs.frPositionRad = frPosRad;
        inputs.blPositionRad = blPosRad;
        inputs.brPositionRad = brPosRad;

        inputs.flPositionTicks = (flPosRad / (2.0 * Math.PI)) * DriveConstants.TICKS_PER_REV;
        inputs.frPositionTicks = (frPosRad / (2.0 * Math.PI)) * DriveConstants.TICKS_PER_REV;
        inputs.blPositionTicks = (blPosRad / (2.0 * Math.PI)) * DriveConstants.TICKS_PER_REV;
        inputs.brPositionTicks = (brPosRad / (2.0 * Math.PI)) * DriveConstants.TICKS_PER_REV;

        inputs.flAppliedPower = flPower;
        inputs.frAppliedPower = frPower;
        inputs.blAppliedPower = blPower;
        inputs.brAppliedPower = brPower;

        // 模擬轉向角速度與角度積分 (右轉時右輪反轉、左輪正轉)
        double turnInput = ((flPower + blPower) - (frPower + brPower)) / 2.0;
        inputs.yawVelocityDegPerSec = turnInput * MAX_ANGULAR_VELOCITY_DEG_PER_SEC;
        yawDeg += inputs.yawVelocityDegPerSec * dt;
        yawDeg = AngleUnit.normalizeDegrees(yawDeg);

        inputs.yawDegrees = yawDeg;
        inputs.yawRadians = Math.toRadians(yawDeg);
        inputs.pitchDegrees = 0.0;
        inputs.rollDegrees = 0.0;
        inputs.imuConnected = true;
    }

    @Override
    public void setWheelPowers(double fl, double fr, double bl, double br) {
        this.flPower = Math.max(-1.0, Math.min(1.0, fl));
        this.frPower = Math.max(-1.0, Math.min(1.0, fr));
        this.blPower = Math.max(-1.0, Math.min(1.0, bl));
        this.brPower = Math.max(-1.0, Math.min(1.0, br));
    }

    @Override
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        // 模擬環境無需實體動作
    }

    @Override
    public void resetHeading() {
        yawDeg = 0.0;
    }

    @Override
    public void setHeading(double headingDeg) {
        yawDeg = headingDeg;
    }
}
