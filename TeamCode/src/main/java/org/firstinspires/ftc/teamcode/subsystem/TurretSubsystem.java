package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.shooting.AngleMath;

/**
 * 旋轉砲台。角度（弧度）以車頭方向為 0。開機時砲台必須在中心位置（編碼器當下位置視為 0）。
 * 目標超出 MIN_RAD～MAX_RAD 時只夾限，不可穿越線材限位。
 */
public class TurretSubsystem extends SubsystemBase {

    private final Telemetry telemetry;
    // 參數都在 Constants.Turret；這裡只放換算結果
    private static final double TICKS_PER_RAD = Constants.Turret.TICKS_PER_REV / (2 * Math.PI);

    private final DcMotorEx motor;
    private double targetRad;
    private double ffRadPerSec = 0;
    private boolean enabled = false;   // stop() 之後不再出力

    public TurretSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        motor = hardwareMap.get(DcMotorEx.class, Constants.Turret.MOTOR);
        motor.setDirection(Constants.Turret.DIRECTION);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setTargetRad(double rad, double feedforwardRadPerSec) {
        targetRad = AngleMath.clamp(rad, Constants.Turret.MIN_RAD, Constants.Turret.MAX_RAD);   // 超出限位就停在邊界
        ffRadPerSec = feedforwardRadPerSec;
        enabled = true;
    }

    public double getAngleRad() {
        return motor.getCurrentPosition() / TICKS_PER_RAD;
    }
    public boolean atTarget() {
        return Math.abs(targetRad - getAngleRad()) <= Constants.Turret.TOLERANCE_RAD;
    }
    public boolean isTargetReachable(double rad) {
        return rad >= Constants.Turret.MIN_RAD && rad <= Constants.Turret.MAX_RAD;
    }
    public void stop() {
        enabled = false;
        motor.setPower(0);
    }
    @Override
    public void periodic() {
        if (!enabled) return;

        double error = targetRad - getAngleRad();
        double power = Constants.Turret.KP * error + Constants.Turret.KV * ffRadPerSec;
        power = AngleMath.clamp(power, -Constants.Turret.MAX_POWER, Constants.Turret.MAX_POWER);
        motor.setPower(power);

        telemetry.addData("turret deg", Math.toDegrees(getAngleRad()));
        telemetry.addData("turret target deg", Math.toDegrees(targetRad));
    }
}
