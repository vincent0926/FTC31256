package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;

/**
 * 飛輪。用 DcMotorEx 內建速度模式（RUN_USING_ENCODER），單位 RPS（每秒圈數，以編碼器所在軸計）。
 * 目標 > 0 且實際轉速與目標差在 RPS_TOLERANCE 內才算達速；stop() 直接斷電，停止時放鬆（FLOAT）。
 */
public class FlywheelSubsystem extends SubsystemBase {

    private final DcMotorEx dcMotorEx;
    private final Telemetry telemetry;
    private double targetRps;
    public FlywheelSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        dcMotorEx = hardwareMap.get(DcMotorEx.class, Constants.Flywheel.MOTOR);
        dcMotorEx.setDirection(Constants.Flywheel.DIRECTION);
        dcMotorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        dcMotorEx.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void setTargetRps(double rps) {
        targetRps = rps;
        dcMotorEx.setVelocity(Constants.Flywheel.TICKS_PER_REV * rps);
    }
    public void stop() {
        dcMotorEx.setPower(0.0);
        targetRps = 0.0;
    }

   public double getRps() {
        return (dcMotorEx.getVelocity() / Constants.Flywheel.TICKS_PER_REV);
    }

   public boolean atSpeed() {
        return (targetRps > 0.0 && Math.abs(getRps() - targetRps) <= Constants.Flywheel.RPS_TOLERANCE);
    }
}
