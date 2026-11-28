package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/**
 * 全機器人共用常數。
 * 硬體名稱要和 Driver Station 的 Robot Configuration 完全一致。
 * 單位：位置＝英吋、角度＝弧度（與 Pedro 一致）；標明「度」的除外。
 * 標「需實測」的數字都是占位值，不是已驗證的數字。
 */
public final class Constants {

    private Constants() {}

    public static final class Drive {
        public static final String FRONT_LEFT  = "frontLeft";
        public static final String FRONT_RIGHT = "frontRight";
        public static final String BACK_LEFT   = "backLeft";
        public static final String BACK_RIGHT  = "backRight";

        // IMU（Control Hub 內建）安裝方向：依 Hub 上 REV 標誌與 USB 孔朝向設定，需實測
        public static final String IMU = "imu";
        public static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIRECTION =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        public static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIRECTION =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

        // 按住右肩鍵時的速度比例
        public static final double SLOW_SCALE = 0.5;
    }

    public static final class Intake {
        public static final String MOTOR = "intake";
        public static final boolean INVERTED = false;

        public static final double IN_POWER  = 1.0;
        public static final double OUT_POWER = -0.6;   // 吐球、卡球時反轉
    }

    public static final class Feeder {
        public static final String MOTOR = "feeder";
        public static final boolean INVERTED = false;

        public static final double FEED_POWER = 1.0;
    }

    public static final class Flywheel {
        public static final String MOTOR = "flywheel";
        public static final boolean INVERTED = false;

        // 飛輪編碼器每圈 tick 數（goBILDA 5203 系列馬達軸 = 28），轉速以編碼器所在軸計
        public static final double TICKS_PER_REV = 28;

        public static final double IDLE_RPS      = 0;    // 待機轉速，需實測
        public static final double RPS_TOLERANCE = 2;    // 誤差在此範圍內才算達速
    }

    /** 仰角機構。假設原本的 compression 伺服就是仰角，需確認 */
    public static final class Hood {
        public static final String SERVO = "compression";

        public static final double MIN_DEG   = 0;     // 需實測，避免伺服頂到機構
        public static final double MAX_DEG   = 180;   // 需實測
        public static final double START_DEG = 90;
        public static final double SETTLE_MS = 300;   // 伺服無回授，送出指令後等這麼久視為到位
        public static final double TOLERANCE_DEG = 1;
    }

    public static final class Turret {
        public static final String MOTOR = "turret";  // 需和 Robot Configuration 一致
        public static final boolean INVERTED = false;

        // 編碼器 tick 換算到砲台輸出軸一圈，需實測
        public static final double TICKS_PER_REV_OUTPUT = 1000;

        // 限位：實際行程未知，先預設有限位，需實測。0 = 砲台朝向車頭
        public static final double MIN_RAD = -Math.PI;
        public static final double MAX_RAD =  Math.PI;
        public static final double TOLERANCE_RAD = Math.toRadians(2);

        public static final double KP = 0;   // 需實測
        public static final double KV = 0;   // 角速度前饋，需實測
    }

    /** 射擊解算用的占位查表（距離英吋 → 仰角度、轉速 RPS、飛行時間秒），需實測 */
    public static final class Shooter {
        public static final double[] TABLE_DIST_IN   = {30, 60, 90, 120};
        public static final double[] TABLE_HOOD_DEG  = {30, 45, 60, 70};
        public static final double[] TABLE_RPS       = {40, 50, 60, 70};
        public static final double[] TABLE_TOF_SEC   = {0.4, 0.55, 0.7, 0.85};

        public static final int SOLVER_ITERATIONS = 3;

        // 位姿太久沒被 tag 修正時是否擋住射擊（預設只警告不擋）
        public static final boolean BLOCK_ON_STALE_POSE = false;
        public static final double  POSE_STALE_S = 30;
    }

    public static final class Vision {
        public static final String CAMERA_NAME = "Webcam 1";   // 需和 Robot Configuration 一致
        public static final int WIDTH  = 640;
        public static final int HEIGHT = 480;

        // 鏡頭相對機器人中心的外參（英吋、度），需實測
        public static final double CAM_X = 0, CAM_Y = 0, CAM_Z = 0;
        public static final double CAM_YAW_DEG = 0, CAM_PITCH_DEG = 0, CAM_ROLL_DEG = 0;

        // 量測過濾門檻，需實測
        public static final double MAX_SPEED_IN_S       = 20;
        public static final double MAX_OMEGA_RAD_S      = 1.0;
        public static final int    MIN_TAGS             = 1;
        public static final double MIN_DECISION_MARGIN  = 30;
        public static final double MAX_DISTANCE_IN      = 100;

        // 修正增益（航向比位置低），需實測
        public static final double POSITION_GAIN = 0.2;
        public static final double HEADING_GAIN  = 0.05;

        public static final int HISTORY_CAPACITY = 100;
    }

    /** 場地資訊（Pedro 座標，英吋），全部需實測／依當季場地填入 */
    public static final class Field {
        public static final double RED_GOAL_X = 0,  RED_GOAL_Y = 0;
        public static final double BLUE_GOAL_X = 0, BLUE_GOAL_Y = 0;

        public static final double START_X = 72, START_Y = 72, START_HEADING = 0;
    }
}
