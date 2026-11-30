package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.shooting.AngleMath;


public class ArmSubsystem extends SubsystemBase {

    private final Telemetry telemetry;
    private final Servo servo;
    private double target;
    private long commandTimeMs;

    public ArmSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        servo = hardwareMap.get(Servo.class, Constants.Arm.ArmServo);
        servo.setDirection(Constants.Arm.DIRECTION);
        servo.scaleRange(0, 1);
        target = Constants.Arm.START_DEG;
        servo.setPosition(target / Constants.Arm.RANGE_DEG);
        commandTimeMs = System.currentTimeMillis();
    }

    public void setAngleDeg(double deg) {
        double clamped = Math.max(Constants.Arm.MIN_DEG, Math.min(deg, Constants.Arm.MAX_DEG));
        if (Math.abs(clamped - target) > Constants.Hood.CHANGE_THRESHOLD_DEG) {
            target = clamped;
            servo.setPosition(target / Constants.Arm.RANGE_DEG);
            commandTimeMs = System.currentTimeMillis();
        }
    }

    public double getTargetDeg() {
        return (target);
    }

    public boolean atTarget() {
        return (System.currentTimeMillis() - commandTimeMs) >= Constants.Arm.SETTLE_MS;
    }
}
