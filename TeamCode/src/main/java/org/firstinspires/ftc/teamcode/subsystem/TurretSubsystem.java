package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * 旋轉砲台。角度（弧度）以車頭方向為 0。開機時砲台必須在中心位置（編碼器當下位置視為 0）。
 * 目標超出 MIN_RAD～MAX_RAD 時只夾限，不可穿越線材限位。
 */
public class TurretSubsystem extends SubsystemBase {

    private final Telemetry telemetry;

    public TurretSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        // TODO: Motor、編碼器歸零、閉迴路
    }

    public void setTargetRad(double rad, double feedforwardRadPerSec) { /* TODO: 用 AngleMath.clamp 夾限 */ }

    public double getAngleRad() { return 0; }                        // TODO
    public boolean atTarget() { return false; }                      // TODO
    public boolean isTargetReachable(double rad) { return false; }   // TODO: 在限位範圍內才為 true
    public void stop() { /* TODO */ }
}
