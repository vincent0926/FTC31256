package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;

/**
 * 仰角（伺服，角度為單位，0～180 度）。伺服沒有回授，到位判斷靠等待時間
 */
public class HoodSubsystem extends SubsystemBase {

    private final Telemetry telemetry;
    private final Servo servo;
    private double target;
    private long commandTimeMs;

    public HoodSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        servo = hardwareMap.get(Servo.class, Constants.Hood.SERVO);
        servo.setDirection(Constants.Hood.DIRECTION);
        servo.scaleRange(0, 1);
        target = Constants.Hood.START_DEG;
        servo.setPosition(target / Constants.Hood.RANGE_DEG);
        commandTimeMs = System.currentTimeMillis();
    }

    public void setAngleDeg(double deg) {
        double clamped = Math.max(Constants.Hood.MIN_DEG, Math.min(deg, Constants.Hood.MAX_DEG));
        if (Math.abs(clamped - target) > Constants.Hood.CHANGE_THRESHOLD_DEG) {
            target = clamped;
            servo.setPosition(target / Constants.Hood.RANGE_DEG);
            commandTimeMs = System.currentTimeMillis();
        }
    }

    public double getTargetDeg() {
        return (target);
    }

    public boolean atTarget() {
        return (System.currentTimeMillis() - commandTimeMs) >= Constants.Hood.SETTLE_MS;
    }
}
