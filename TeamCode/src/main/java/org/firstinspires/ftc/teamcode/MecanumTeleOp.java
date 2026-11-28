package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;

@TeleOp(name = "Mecanum TeleOp", group = "Command")
public class MecanumTeleOp extends CommandOpMode {

    private RobotContainer robot;

    @Override
    public void initialize() {
        // Subsystem 建立與按鍵綁定都在 RobotContainer
        robot = new RobotContainer(hardwareMap, telemetry, gamepad1, gamepad2);

        // TODO: 所有 LynxModule 設為 BulkCachingMode.MANUAL（降低 loop time 的第一優先）
    }

    @Override
    public void run() {
        // TODO: 每個 loop 開頭先對每個 LynxModule 呼叫 clearBulkCache()
        // TODO: 用 LoopTimer 量測，telemetry 顯示 avgMs / maxMs
        super.run();
        telemetry.update();
    }
}
