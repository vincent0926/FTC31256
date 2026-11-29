package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;

/**
 * 仰角（伺服，單位：度）。目標夾在 Constants.Hood.MIN_DEG～MAX_DEG，伺服位置 = 角度 / RANGE_DEG。
 * 伺服沒有回授：角度變動超過 CHANGE_THRESHOLD_DEG 才重送指令並重新計時，經過 SETTLE_MS 視為到位。
 * 開機時轉到 START_DEG，並重新計時，所以開機後 SETTLE_MS 內 atTarget() 為 false。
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
