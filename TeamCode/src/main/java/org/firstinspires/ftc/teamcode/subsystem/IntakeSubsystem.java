package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;

/** 吸球。只執行，不做決策 */
public class IntakeSubsystem extends SubsystemBase {
    private  final Motor motor;
    private final Telemetry telemetry;

    public IntakeSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        motor = new Motor(hardwareMap, Constants.Intake.MOTOR);
        motor.setInverted(Constants.Intake.INVERTED);
        motor.setRunMode(Motor.RunMode.RawPower);
        motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
    }

    public void in(){
        motor.set(Constants.Intake.IN_POWER);
    }
    public void out(){
        motor.set(Constants.Intake.OUT_POWER);
    }
    public void stop(){
        motor.set(0.0);
    }
}
