package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;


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
