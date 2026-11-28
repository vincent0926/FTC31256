package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.adafruit.AdafruitBNO055IMUNew;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * 麥克納姆底盤（場地坐標系）。
 * 原版備份在 TeamCode/_backup_before_refactor/ 。
 * 先用 SolversLib 的 MecanumDrive 寫（做法 A），之後再換成自己算輪子公式（做法 B）。
 */
public class DriveSubsystem extends SubsystemBase {

    private final Telemetry telemetry;

    private final Motor FLmotor; // 左前輪
    private final Motor BLmotor; // 左後輪
    private final Motor FRmotor; // 右前輪
    private final Motor BRmotor; // 右後輪

    private final MecanumDrive drive;
    private double speedScale = 1.0;
    private final IMU imu;

    public DriveSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        FLmotor = new Motor(hardwareMap, "FLmotor");
        BLmotor = new Motor(hardwareMap, "BLmotor");
        FRmotor = new Motor(hardwareMap, "FRmotor");
        BRmotor = new Motor(hardwareMap, "BRmotor");
        drive = new MecanumDrive(FLmotor, FRmotor, BLmotor, BRmotor);
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT)));
        imu.resetYaw();

        FLmotor.setInverted(false);
        BLmotor.setInverted(false);
        FRmotor.setInverted(true);
        BRmotor.setInverted(true);

        FLmotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        BLmotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        FRmotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        BRmotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        FLmotor.setRunMode(Motor.RunMode.RawPower);
        BLmotor.setRunMode(Motor.RunMode.RawPower);
        FRmotor.setRunMode(Motor.RunMode.RawPower);
        BRmotor.setRunMode(Motor.RunMode.RawPower);


    }

    public double getHeadingDeg() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    public void drive(double strafe, double forward, double turn) {
        drive.driveFieldCentric(
                strafe * speedScale,
                forward * speedScale,
                turn * speedScale,
                getHeadingDeg());
    }

    public void resetHeading() {
        imu.resetYaw();
    }

    public void stop() {
        drive.stop();
    }

    public void setSpeedScale(double scale) {
        speedScale = scale;
    }
}
