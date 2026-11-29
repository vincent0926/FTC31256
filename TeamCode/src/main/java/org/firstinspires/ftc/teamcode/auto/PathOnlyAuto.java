package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.command.FollowPathCommand;
import org.firstinspires.ftc.teamcode.localization.Pose2d;

import java.util.List;

/**
 * 自動路線測試：只跑 AutoPaths 的 8 段路徑，不控制任何機構。
 * 先上機確認車子照路線走，再另外做加入射擊、吸球的版本。
 *
 * 上機注意：
 *  - Foresight 參數還是暫定值（pedro/Constants），沒跑 ForesightTuner 前路線可能跟不準、會晃
 *  - 車子要擺在 AutoPaths.start（57.96, 8.4，航向 270°）；擺錯位置，Pedro 會以為自己在起點，整條路線一起偏
 *  - 第一次跑請有人守著 Driver Hub 的停止鍵
 */
@Autonomous(name = "Path Only Auto", group = "Command")
public class PathOnlyAuto extends CommandOpMode {

    private RobotContainer robot;
    private List<LynxModule> hubs;
    private final ElapsedTime loopClock = new ElapsedTime();

    @Override
    public void initialize() {
        // false：不綁搖桿與按鍵，底盤只聽 FollowPathCommand
        robot = new RobotContainer(hardwareMap, telemetry, gamepad1, gamepad2, false);

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // 視覺先關：FieldTransform 的旋轉角還沒上機確認，避免錯誤的修正把位姿拉歪
        if (robot.vision != null) robot.vision.setEnabled(false);

        AutoPaths paths = new AutoPaths();

        // 起始位姿設成路線起點（PoseFactory 已經把 270° 轉成弧度）
        Pose start = paths.start;
        robot.poseEstimator.setPose(new Pose2d(start.x(), start.y(), start.heading()));

        schedule(new SequentialCommandGroup(
                follow(paths.path1()),
                follow(paths.path2()),
                follow(paths.penStroke()),
                follow(paths.path4()),
                follow(paths.path5()),
                follow(paths.path6()),
                follow(paths.penStroke_2()),
                follow(paths.path8())
        ));
    }

    @Override
    public void run() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();   // 每圈先清快取，才會讀到新的編碼器值
        }

        super.run();

        telemetry.addData("loop ms", loopClock.milliseconds());
        loopClock.reset();
        telemetry.update();
    }

    private FollowPathCommand follow(com.pedropathing.paths.Path path) {
        return new FollowPathCommand(robot.poseEstimator, robot.drive, path);
    }
}
