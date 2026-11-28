package org.firstinspires.ftc.teamcode.localization;

/** 不依賴 SDK 的位姿：x、y 英吋，heading 弧度（Pedro 座標） */
public final class Pose2d {
    public final double x, y, heading;

    public Pose2d(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }
}
