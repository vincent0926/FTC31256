package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * 全機器人共用常數。改參數只改這裡，子系統裡不放數字。
 * 硬體名稱要和 Driver Hub 的 Robot Configuration 完全一致。
 * 單位：位置＝英吋、角度＝弧度（與 Pedro 一致）；名稱標明 DEG（度）、MS（毫秒）的除外。
 * 標「需實測」的數字都是占位值，不是已驗證的數字。
 *
 * 不在這裡的：底盤馬達、里程計輪、IMU、Pedro 跟路徑參數都在 pedro/Constants.java
 * （Pedro 的 tuner 會印出整段設定，直接貼回那個檔案）。
 */
public final class Constants {

    private Constants() {}

    public static final class Drive {
        // 底盤馬達名稱、方向、IMU 方向在 pedro/Constants.java

        /** 按住右肩鍵時的速度比例 */
        public static final double SLOW_SCALE = 0.5;
    }

    public  static final class Arm {
        public static final String ArmServo = "ArmServo";
        public static final Servo.Direction DIRECTION = Servo.Direction.REVERSE;

        /** 伺服全行程對應的角度：position 0～1 對應 0～RANGE_DEG */
        public static final double RANGE_DEG = 90;
        public static final double MIN_DEG   = 0;     // 需實測，避免伺服頂到機構
        public static final double MAX_DEG   = 90;   // 需實測
        public static final double START_DEG = 0;     // 開機位置

        /** 目標角度變動超過這個值（度）才重送指令、重新計時 */
        public static final double CHANGE_THRESHOLD_DEG = 0.5;
        /** 送出指令後等這麼久（毫秒）視為到位 */
        public static final long SETTLE_MS = 300;
    }
    public static final class Intake {
        public static final String MOTOR = "intakeMotor";
        public static final boolean INVERTED = true;

        public static final double IN_POWER  = 0.5;
        public static final double OUT_POWER = -0.5;   // 吐球、卡球時反轉
    }

    /** 軌道送球（OrbitSubsystem） */
    public static final class Orbit {
        public static final String MOTOR = "feeder";
        public static final boolean INVERTED = false;

        public static final double FEED_POWER = 0.5;
    }

    public static final class Flywheel {
        public static final String MOTOR = "shooterMotor";
        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

        /** 飛輪編碼器每圈 tick 數（goBILDA 5203 系列馬達軸 = 28），轉速以編碼器所在軸計 */
        public static final double TICKS_PER_REV = 28;

        /** 實際轉速與目標差在這個範圍內（RPS）才算達速 */
        public static final double RPS_TOLERANCE = 2;
    }

    /** 仰角伺服。沒有回授，到位判斷靠等待時間 */
    public static final class Hood {
        public static final String SERVO = "hoodServo";
        public static final Servo.Direction DIRECTION = Servo.Direction.REVERSE;

        /** 伺服全行程對應的角度：position 0～1 對應 0～RANGE_DEG */
        public static final double RANGE_DEG = 180;
        public static final double MIN_DEG   = 0;     // 需實測，避免伺服頂到機構
        public static final double MAX_DEG   = 180;   // 需實測
        public static final double START_DEG = 0;     // 開機位置

        /** 目標角度變動超過這個值（度）才重送指令、重新計時 */
        public static final double CHANGE_THRESHOLD_DEG = 0.5;
        /** 送出指令後等這麼久（毫秒）視為到位 */
        public static final long SETTLE_MS = 300;
    }

    public static final class Turret {
        public static final String MOTOR = "turretMotor";
        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

        /** 砲台轉一整圈的 tick 數（馬達編碼器 × 齒輪比），需實測 */
        public static final double TICKS_PER_REV = 1000;

        /** 限位，0 = 砲台朝向車頭。需實測；沒有滑環的話先縮小到 ±90° */
        public static final double MIN_RAD = Math.toRadians(-360);
        public static final double MAX_RAD = Math.toRadians(360);
        public static final double TOLERANCE_RAD = Math.toRadians(2);

        public static final double KP = 1.0;         // 先小，上機再調
        public static final double KV = 0.0;         // 角速度前饋，先關掉
        public static final double MAX_POWER = 0.3;  // 第一次上機的安全上限
    }

    /** 射擊解算用的查表（距離英吋 → 仰角度、轉速 RPS、飛行時間秒），需實測 */
    public static final class Shooter {
        public static final double[] TABLE_DIST_IN   = {30, 60, 90, 120};
        public static final double[] TABLE_HOOD_DEG  = {30, 45, 60, 70};
        public static final double[] TABLE_RPS       = {40, 50, 60, 70};
        public static final double[] TABLE_TOF_SEC   = {0.4, 0.55, 0.7, 0.85};

        public static final int SOLVER_ITERATIONS = 3;

        // 位姿太久沒被 tag 修正時是否擋住射擊（預設只警告不擋），M5 視覺才會用到
        public static final boolean BLOCK_ON_STALE_POSE = false;
        public static final double  POSE_STALE_S = 30;
    }

    /** Limelight 3A。鏡頭位置在 Limelight 網頁介面設定，不在這裡 */
    public static final class Vision {
        public static final String LIMELIGHT = "limelight-ftc";
        public static final int PIPELINE = 0;
        /** 結果比這個舊（毫秒）就不收 */
        public static final long MAX_STALENESS_MS = 100;

        // 量測過濾門檻，需實測
        public static final double MAX_SPEED_IN_S       = 20;
        public static final double MAX_OMEGA_RAD_S      = 1.0;
        public static final int    MIN_TAGS             = 1;
        public static final double MAX_DISTANCE_IN      = 100;

        // 修正增益（航向比位置低），需實測
        public static final double POSITION_GAIN = 0.2;
        public static final double HEADING_GAIN  = 0.05;

        public static final int HISTORY_CAPACITY = 100;
    }

    /** 場地資訊（Pedro 座標，英吋），全部需實測／依當季場地填入 */
    public static final class Field {
        public static final double RED_GOAL_X = 0,  RED_GOAL_Y = 144;
        public static final double BLUE_GOAL_X = 0, BLUE_GOAL_Y = 0;

        public static final double START_X = 72, START_Y = 72, START_HEADING = 0;

        /** FTC 座標轉 Pedro 座標要轉的角度，只可能是 0／90／180／270，需上機用位移方向決定 */
        public static final double FTC_TO_PEDRO_ROT_DEG = 0;

        /** 半個場地長（英吋）：FTC 原點在場地中央，Pedro 原點在角落，兩者差這麼多 */
        public static final double HALF_FIELD_IN = 72;
    }

    /** 自動路線 */
    public static final class Auto {
        /** 每段路徑最多跑多久（毫秒），超過就強制結束、換下一段，避免卡在終點附近一直晃。需依路線長度實測 */
        public static final long PATH_TIMEOUT_MS = 5000;
    }
}
