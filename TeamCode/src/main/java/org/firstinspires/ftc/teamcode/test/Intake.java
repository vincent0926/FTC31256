package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystem;

@TeleOp(name = "Test: Flywheel", group = "Test")
public class Intake extends CommandOpMode {

    private IntakeSubsystem intake;
    private GamepadEx pad;


    @Override
    public void initialize() {
        intake = new IntakeSubsystem(hardwareMap, telemetry);
        pad = new GamepadEx(gamepad1);

        pad.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(new InstantCommand(() -> {
                    intake.in();
                }));
        pad.getGamepadButton(GamepadKeys.Button.B)
                .whenPressed(new InstantCommand(() -> {
                    intake.stop();
                }));
    }

    @Override
    public void run() {
        super.run();   // 一定要呼叫：按鍵綁定和 subsystem 的 periodic() 都靠它

    }
}
