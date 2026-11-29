package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.shooting.AngleMath;

public final class FieldTransform {
    private FieldTransform(){}

    public static Pose2d ftcToPedro(Pose2d ftc) {
        double theta = Math.toRadians(Constants.Field.FTC_TO_PEDRO_ROT_DEG);
        double cos = Math.cos(theta);
        double sin = Math.sin(theta);

        // 旋轉公式：x' = x·cos − y·sin，y' = x·sin + y·cos
        double x = ftc.x * cos - ftc.y * sin + 72;
        double y = ftc.x * sin + ftc.y * cos + 72;
        double heading = AngleMath.normalize(ftc.heading + theta);

        return new Pose2d(x, y, heading);
    }
}
