package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Subsystem.Drive.DriveIO;
import org.firstinspires.ftc.teamcode.Subsystem.Drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.Util.DriveUtil;

/**
 * 麥克納姆輪遙控操作模式 (Mecanum TeleOp OpMode)
 * 基於 IO 架構開發，支援場地導向 (Field-Centric) 與機器人導向 (Robot-Centric) 即時切換。
 */
@TeleOp(name = "Mecanum TeleOp (IO Architecture)", group = "Drive")
public class MecanumTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {
        // 初始化機器人與驅動子系統
        Robot robot = new Robot();
        robot.init(hardwareMap);
        DriveSubsystem drive = robot.getDriveSubsystem();

        telemetry.addLine(">> 機器人 IO 架構初始化完成！");
        telemetry.addLine(">> 按 Start 開始控制");
        telemetry.update();

        waitForStart();

        boolean lastBumperState = false;

        while (opModeIsActive()) {
            // 1. 週期性更新子系統與感測器讀數
            robot.periodic();

            // 2. 讀取搖桿輸入 (FTC 搖桿 left_stick_y 向前推為負值，取負轉為正)
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double rotate = gamepad1.right_stick_x;

            // 套用死區過濾微小飄移
            forward = DriveUtil.applyDeadband(forward, DriveConstants.JOYSTICK_DEADBAND);
            strafe = DriveUtil.applyDeadband(strafe, DriveConstants.JOYSTICK_DEADBAND);
            rotate = DriveUtil.applyDeadband(rotate, DriveConstants.JOYSTICK_DEADBAND);

            // 3. 按鍵功能：
            // [Left Bumper] 單擊切換 Field-Centric / Robot-Centric 模式
            if (gamepad1.left_bumper && !lastBumperState) {
                drive.toggleFieldCentric();
            }
            lastBumperState = gamepad1.left_bumper;

            // [Trigger] 按住扳機鍵進入慢速微調模式 (Precision Mode)
            boolean slowMode = gamepad1.right_trigger > 0.3 || gamepad1.left_trigger > 0.3;
            drive.setSlowMode(slowMode);

            // [A 鍵 或 Options 鍵] 陀螺儀航向重設 (校正當前機器人朝向為 0 度)
            if (gamepad1.a || gamepad1.options) {
                drive.resetHeading();
            }

            // 4. 驅動底盤
            drive.drive(forward, strafe, rotate);

            // 5. Driver Station 即時遙測資料監控 (Telemetry)
            DriveIO.DriveIOInputs inputs = drive.getInputs();
            telemetry.addData("驅動模式", drive.isFieldCentric() ? "場地導向 (Field-Centric)" : "機器人導向 (Robot-Centric)");
            telemetry.addData("慢速模式", drive.isSlowMode() ? "開啟 (40%)" : "關閉 (100%)");
            telemetry.addData("當前航向角 (Yaw)", "%.1f°", drive.getHeadingDegrees());
            telemetry.addData("馬達輸出功率", "FL: %.2f | FR: %.2f | BL: %.2f | BR: %.2f",
                    inputs.flAppliedPower, inputs.frAppliedPower, inputs.blAppliedPower, inputs.brAppliedPower);
            telemetry.addData("編碼器位置 (Ticks)", "FL: %.0f | FR: %.0f | BL: %.0f | BR: %.0f",
                    inputs.flPositionTicks, inputs.frPositionTicks, inputs.blPositionTicks, inputs.brPositionTicks);
            telemetry.addData("IMU 狀態", inputs.imuConnected ? "正常連線" : "未連線/錯誤");
            telemetry.addLine("\n[控制說明]");
            telemetry.addLine("- 左搖桿: 平移前後左右 | 右搖桿: 原地自轉");
            telemetry.addLine("- LB 鍵: 切換場地/車身導向 | A/Options 鍵: 重設陀螺儀航向");
            telemetry.addLine("- LT/RT 扳機: 按住慢速微調");
            telemetry.update();
        }

        // 停止時確保馬達安全歸零
        drive.stop();
    }
}
