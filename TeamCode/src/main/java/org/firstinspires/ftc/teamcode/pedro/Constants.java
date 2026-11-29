package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Pedro Pathing 設定：底盤、兩輪定位器、Foresight 跟路徑演算法。
 * 底盤馬達與 IMU 只在這裡設定一次（DriveSubsystem 不再自己建馬達、不碰 IMU）。
 * 本檔的值都還沒調參：跑完 TwoWheelTuner／ForesightTuner 後，把它們印出的設定整段貼回來取代。
 */
public class Constants {

    /** 底盤：名稱與方向照舊版 DriveSubsystem（setInverted(true) = REVERSE），上機用 MecanumTuner 確認 */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FLmotor");
        c.frontRightName.set("FRmotor");
        c.backLeftName.set("BLmotor");
        c.backRightName.set("BRmotor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    /** 兩輪定位器：數字全是暫定，跑 TwoWheelTuner 後整段取代 */
    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        // TODO 上機確認：里程計輪插在哪顆馬達的編碼器插槽，就填那顆馬達的名稱
        c.xPodName.set("FLmotor");   // 前後方向的里程計輪
        c.yPodName.set("BRmotor");   // 左右方向的里程計輪
        c.imuName.set("imu");
        c.xPodOffset.set(0.0);
        c.yPodOffset.set(0.0);
        c.forwardTicksToInches.set(0.002);
        c.strafeTicksToInches.set(0.002);
        c.xPodDirection.set(Encoder.FORWARD);
        c.yPodDirection.set(Encoder.FORWARD);
        // IMU 方向照舊版 DriveSubsystem
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT)));
    });

    /**
     * ⚠ 全部是暫定值，只是為了讓 Follower 建得起來（這 12 項 Pedro 規定必填）。
     * TeleOp 是 MANUAL 模式用不到；跑自動路線前一定要先跑 ForesightTuner 換掉。
     */
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        c.forwardTranslational.set(Controller.proportional(0.1));
        c.strafeTranslational.set(Controller.proportional(0.1));
        c.headingFeedback.set(Controller.proportional(1.0));
        c.coast.set(Controller.proportionalFeedforward(0.01));
        c.brake.set(Controller.proportionalFeedforward(0.01));
        c.linearBrakeCoefficients.set(Matrix.diag(0.01, 0.01));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.001, 0.001));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.01, 0.001));
        c.maxAchievableForwardVelocity.set(50.0);
        c.maxAchievableStrafeVelocity.set(40.0);
        c.naturalForwardDeceleration.set(30.0);
        c.naturalStrafeDeceleration.set(30.0);
    });

    /** 參數順序：定位器、底盤、演算法 */
    public static Follower create(HardwareMap h) {
        return new Follower(
                new TwoWheelLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig));
    }
}
