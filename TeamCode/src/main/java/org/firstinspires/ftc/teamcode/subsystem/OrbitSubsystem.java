package org.firstinspires.ftc.teamcode.subsystem;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;

/** 送球：把球推進飛輪。發射時機由 ShootCommand 決定 */
public class OrbitSubsystem extends SubsystemBase {

    private final Motor motor;
    private final Telemetry telemetry;

    public OrbitSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        motor = new Motor(hardwareMap, Constants.Orbit.MOTOR);
        motor.setInverted(Constants.Orbit.INVERTED);
        motor.setRunMode(Motor.RunMode.RawPower);
        // 停止時放鬆（FLOAT）。如果球會自己滑進飛輪，改成 BRAKE
        motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
    }

    public void in() {
        motor.set(Constants.Orbit.FEED_POWER);
    }

    public void stop() {
        motor.stopMotor();
    }

    @Override
    public void periodic() {
        telemetry.addData("Feeder power", motor.get());
    }
}
