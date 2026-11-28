package org.firstinspires.ftc.teamcode.subsystem;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants;

public class DriveSubsystem extends SubsystemBase {

    private final MecanumDrive drive;
    private final IMU imu;
    private final Telemetry telemetry;
    //百分比速度↓
    private double speedScale = 1.0;

    public DriveSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // 硬體名稱定義在 Constants.Drive
        Motor frontLeft  = new Motor(hardwareMap, Constants.Drive.FRONT_LEFT);
        Motor frontRight = new Motor(hardwareMap, Constants.Drive.FRONT_RIGHT);
        Motor backLeft   = new Motor(hardwareMap, Constants.Drive.BACK_LEFT);
        Motor backRight  = new Motor(hardwareMap, Constants.Drive.BACK_RIGHT);

        // 右側馬達通常需反轉，依你的機器調整
        frontRight.setInverted(true);
        backRight.setInverted(true);

        for (Motor m : new Motor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setRunMode(Motor.RunMode.RawPower);
            m.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        }

        drive = new MecanumDrive(frontLeft, frontRight, backLeft, backRight);

        imu = hardwareMap.get(IMU.class, Constants.Drive.IMU);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                Constants.Drive.LOGO_DIRECTION,
                Constants.Drive.USB_DIRECTION)));
        imu.resetYaw();
    }

    /**
     * 場地坐標系開車，三個參數範圍都是 -1 ~ 1。
     * forward 是遠離駕駛的方向、strafe 是駕駛的右手邊，與機器人當下朝向無關。
     * 朝向以 IMU yaw 為準（逆時針為正），按下歸零後的朝向即為「前方」。
     */
    public void drive(double forward, double strafe, double turn) {
        drive.driveFieldCentric(
                strafe * speedScale,
                forward * speedScale,
                turn * speedScale,
                getHeadingDeg());
    }

    /** 目前朝向（度，逆時針為正） */
    public double getHeadingDeg() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    /** 把機器人目前朝向設為場地「前方」 */
    public void resetHeading() {
        imu.resetYaw();
    }

    public void stop() {
        drive.stop();
    }

    public void setSpeedScale(double scale) {
        speedScale = scale;
    }

    @Override
    public void periodic() {
        telemetry.addData("Drive speed scale", speedScale);
        telemetry.addData("Heading (deg)", getHeadingDeg());
    }
}