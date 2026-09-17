package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Subsystem.Drive.DriveIO;
import org.firstinspires.ftc.teamcode.Subsystem.Drive.DriveIOHardware;
import org.firstinspires.ftc.teamcode.Subsystem.Drive.DriveIOSim;
import org.firstinspires.ftc.teamcode.Subsystem.Drive.DriveSubsystem;

/**
 * 機器人總容器類別 (Robot Container)
 * 集中管理與組裝所有子系統 (Drive, Hopper, Intake, etc.)，遵循統一的 IO 架構模式。
 */
public class Robot {

    private DriveSubsystem driveSubsystem;

    /**
     * 使用實體硬體初始化機器人
     * @param hardwareMap FTC HardwareMap
     */
    public void init(HardwareMap hardwareMap) {
        DriveIO driveIO = new DriveIOHardware(hardwareMap);
        this.driveSubsystem = new DriveSubsystem(driveIO);

        // 未來擴充子系統時可在此集中初始化：
        // HopperIO hopperIO = new HopperIOHardware(hardwareMap);
        // this.hopperSubsystem = new HopperSubsystem(hopperIO);
    }

    /**
     * 使用離線模擬 IO 初始化機器人 (供測試或無硬體環境使用)
     */
    public void initSim() {
        DriveIO driveIOSim = new DriveIOSim();
        this.driveSubsystem = new DriveSubsystem(driveIOSim);
    }

    /**
     * 週期性更新所有子系統 (於 OpMode 迴圈中呼叫)
     */
    public void periodic() {
        if (driveSubsystem != null) {
            driveSubsystem.periodic();
        }
    }

    /**
     * 獲取驅動底盤子系統
     */
    public DriveSubsystem getDriveSubsystem() {
        return driveSubsystem;
    }
}
