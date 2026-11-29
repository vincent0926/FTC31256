package org.firstinspires.ftc.teamcode.localization;

/**
 * 把自動結束時的位姿交給 TeleOp。
 * 每個 OpMode 都會重新建 PoseEstimator，沒有這個的話 TeleOp 一律從 Constants.Field.START 開始。
 *
 * 用 static 變數：只要 Robot Controller App 沒重開就會留著。
 *  - 自動每圈呼叫 save()，結束時留下的就是最後的位姿
 *  - TeleOp 開始時呼叫 take()：取一次就清空，所以只有「緊接在自動之後」的那一次 TeleOp 會接手，
 *    之後再開 TeleOp（車子可能已經被搬走）就回到預設起點
 */
public final class PoseStorage {

    private PoseStorage() {}

    private static Pose2d autoEndPose = null;

    public static void save(Pose2d pose) {
        autoEndPose = pose;
    }

    public static void clear() {
        autoEndPose = null;
    }

    /** 取出自動結束的位姿並清空；沒有就回傳 null */
    public static Pose2d take() {
        Pose2d p = autoEndPose;
        autoEndPose = null;
        return p;
    }
}
