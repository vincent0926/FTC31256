package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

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
        servo = hardwareMap.get(Servo.class, "hoodServo");
        servo.setDirection(Servo.Direction.REVERSE);
        servo.scaleRange(0, 1);
        servo.setPosition(0);
        commandTimeMs = System.currentTimeMillis();
    }

    public void setAngleDeg(double deg) {
        double clamped = Math.max(0, Math.min(deg, 180));
        if (Math.abs(clamped - target) > 0.5) {
            target = clamped;
            servo.setPosition(target / 180);
            commandTimeMs = System.currentTimeMillis();
        }
    }

    public double getTargetDeg() {
        return (target);
    }

    public boolean atTarget() {
        return (System.currentTimeMillis() - commandTimeMs) >= 300;
    }
}
