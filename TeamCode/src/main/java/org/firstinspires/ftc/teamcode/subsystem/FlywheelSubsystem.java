package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 飛輪：用內建編碼器速度模式（VelocityControl），不在 roboRIO 式軟體迴圈裡算 */
public class FlywheelSubsystem extends SubsystemBase {

    private final Telemetry telemetry;

    public FlywheelSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        // TODO: Motor、VelocityControl、TICKS_PER_REV 換算
    }

    public void setTargetRps(double rps) { /* TODO */ }
    public void stop() { /* TODO */ }

    public double getRps() { return 0; }          // TODO
    public boolean atSpeed() { return false; }    // TODO: 誤差在 Constants.Flywheel.RPS_TOLERANCE 內
}
