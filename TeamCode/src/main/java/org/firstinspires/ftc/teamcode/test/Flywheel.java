package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.subsystem.FlywheelSubsystem;

@TeleOp(name = "Test: Flywheel", group = "Test")
public class Flywheel extends CommandOpMode {

    private FlywheelSubsystem flywheel;
    private GamepadEx pad;
    private double targetRps = 0;

    @Override
    public void initialize() {
        flywheel = new FlywheelSubsystem(hardwareMap, telemetry);
        pad = new GamepadEx(gamepad1);

        pad.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON)
                .whenPressed(new InstantCommand(() -> {
                    targetRps = 30;
                    flywheel.setTargetRps(targetRps);
                }));
        pad.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON)
                .whenPressed(new InstantCommand(() -> {
                    targetRps = 0;
                    flywheel.setTargetRps(targetRps);
                }));
    }

    @Override
    public void run() {
        super.run();   // 一定要呼叫：按鍵綁定和 subsystem 的 periodic() 都靠它
        telemetry.addData("target rps", targetRps);
        telemetry.addData("actual rps", flywheel.getRps());
        telemetry.addData("at speed", flywheel.atSpeed());
        telemetry.update();
    }
}
