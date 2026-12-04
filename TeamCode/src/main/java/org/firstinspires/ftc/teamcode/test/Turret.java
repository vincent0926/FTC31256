package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.subsystem.TurretSubsystem;

/**
 * 砲台單獨測試。gamepad1：
 *   方向鍵右 / 左：目標 +10° / −10°（限位和最近路徑由 TurretSubsystem 處理）
 *   A：回 0°    B：緊急停止（再按方向鍵或 A 會重新啟動）
 *
 * 開機前先把砲台手動擺正在車頭方向，編碼器把開機位置當 0。
 * 校正 TICKS_PER_REV：關掉馬達出力後用手轉砲台一整圈，看 raw ticks 增加多少。
 */
@TeleOp(name = "Test: Turret", group = "Test")
public class Turret extends CommandOpMode {

    private static final double STEP_DEG = 10;

    private TurretSubsystem turret;
    private GamepadEx pad;
    private double requestDeg = 0;   // 你按出來的「要求角度」；實際目標以 turret.getTargetRad() 為準

    @Override
    public void initialize() {
        turret = new TurretSubsystem(hardwareMap, telemetry);
        pad = new GamepadEx(gamepad1);

        pad.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(new InstantCommand(() -> {
                    requestDeg = clampToLimit(requestDeg + STEP_DEG);
                    turret.setTargetRad(Math.toRadians(requestDeg), 0);
                }));
        pad.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(new InstantCommand(() -> {
                    requestDeg = clampToLimit(requestDeg - STEP_DEG);
                    turret.setTargetRad(Math.toRadians(requestDeg), 0);
                }));
        pad.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(new InstantCommand(() -> {
                    requestDeg = 0;
                    turret.setTargetRad(0, 0);
                }));
        pad.getGamepadButton(GamepadKeys.Button.B)
                .whenPressed(new InstantCommand(() -> turret.stop()));
    }

    /** 測試用：要求角度不超出限位，避免連按時被解成另一邊的等效角而突然回轉 */
    private static double clampToLimit(double deg) {
        return Math.max(Math.toDegrees(Constants.Turret.MIN_RAD),
                Math.min(deg, Math.toDegrees(Constants.Turret.MAX_RAD)));
    }

    @Override
    public void run() {
        super.run();   // 一定要呼叫：按鍵綁定和 subsystem 的 periodic() 都靠它
        telemetry.addData("request deg", requestDeg);
        telemetry.addData("resolved target deg", Math.toDegrees(turret.getTargetRad()));
        telemetry.addData("actual deg", Math.toDegrees(turret.getAngleRad()));
        telemetry.addData("at target", turret.atTarget());
        telemetry.addData("raw ticks", turret.getRawTicks());
        telemetry.addData("limit deg", Math.toDegrees(Constants.Turret.MIN_RAD) + " ~ "
                + Math.toDegrees(Constants.Turret.MAX_RAD));
        telemetry.update();
    }
}
