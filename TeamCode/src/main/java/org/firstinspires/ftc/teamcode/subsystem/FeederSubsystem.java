package org.firstinspires.ftc.teamcode.subsystem;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;

/** 送球：把球推進飛輪。發射時機由 ShootCommand 決定 */
public class FeederSubsystem extends SubsystemBase {

    private final Motor motor;
    private final Telemetry telemetry;

    public FeederSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        motor = new Motor(hardwareMap, Constants.Feeder.MOTOR);
        motor.setInverted(Constants.Feeder.INVERTED);
        motor.setRunMode(Motor.RunMode.RawPower);
        // 停止時煞住，避免球自己滑進飛輪
        motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
    }

    public void feed() {
        motor.set(Constants.Feeder.FEED_POWER);
    }

    public void stop() {
        motor.stopMotor();
    }

    @Override
    public void periodic() {
        telemetry.addData("Feeder power", motor.get());
    }
}
