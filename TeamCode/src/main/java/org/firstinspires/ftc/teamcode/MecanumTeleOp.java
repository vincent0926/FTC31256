package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandOpMode;

import java.util.List;

@TeleOp(name = "Mecanum TeleOp", group = "Command")
public class MecanumTeleOp extends CommandOpMode {

    private RobotContainer robot;
    private List<LynxModule> hubs;
    private final ElapsedTime loopClock = new ElapsedTime();

    @Override
    public void initialize() {
        // Subsystem 建立與按鍵綁定都在 RobotContainer
        robot = new RobotContainer(hardwareMap, telemetry, gamepad1, gamepad2);
        hubs = hardwareMap.getAll(LynxModule.class);      // 抓出所有 Hub（Control Hub＋Expansion Hub）
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    @Override
    public void run() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();                    // 1. 先清快取，這圈才會讀到新數值
        }

        super.run();                         // 2. 跑所有 Subsystem 和 Command

        telemetry.addData("loop ms", loopClock.milliseconds());   // 3. 顯示這圈花多久
        loopClock.reset();                   //    重新開始計時
        telemetry.update();
    }
}
