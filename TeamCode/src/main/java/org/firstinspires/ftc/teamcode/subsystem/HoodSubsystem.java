package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 仰角（伺服，角度為單位，0～180 度）。伺服沒有回授，到位判斷靠等待時間 */
public class HoodSubsystem extends SubsystemBase {

    private final Telemetry telemetry;

    public HoodSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        // TODO: 伺服初始化，移到 Constants.Hood.START_DEG
    }

    /** 夾在 Constants.Hood.MIN_DEG ～ MAX_DEG */
    public void setAngleDeg(double deg) { /* TODO */ }

    public double getTargetDeg() { return 0; }    // TODO
    public boolean atTarget() { return false; }   // TODO: 送出指令後超過 SETTLE_MS 視為到位
}
