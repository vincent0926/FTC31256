package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** 吸球。只執行，不做決策 */
public class IntakeSubsystem extends SubsystemBase {
    private  final Motor motor;
    private final Telemetry telemetry;

    public IntakeSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        motor = new Motor(hardwareMap,"intakeMotor");
        motor.setInverted(true);
        motor.setRunMode(Motor.RunMode.RawPower);
        motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
    }

    public void in(){
        motor.set(0.5);
    }
    public void out(){
        motor.set(-0.5);
    }
    public void stop(){
        motor.set(0.0);
    }
}
