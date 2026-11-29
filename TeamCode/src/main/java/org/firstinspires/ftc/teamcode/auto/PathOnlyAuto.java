package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.command.FollowPathCommand;
import org.firstinspires.ftc.teamcode.localization.Pose2d;
import org.firstinspires.ftc.teamcode.localization.PoseStorage;

import java.util.List;

/**
 * 自動路線測試：只跑 AutoPaths 的 8 段路徑，不控制任何機構。
 * 先上機確認車子照路線走，再另外做加入射擊、吸球的版本。
 *
 * 流程（SolversLib CommandOpMode）：
 *  - initialize()：按 INIT 時建物件、設起點。這時還不能 schedule 路徑，
 *    因為 schedule() 會馬上呼叫 initialize()，follow(path1) 就會在 INIT 階段被呼叫
 *  - preRun()：按 START 後執行一次，這時才 schedule 路徑
 *  - run()：每圈跑 scheduler，並把位姿存進 PoseStorage 給 TeleOp 接手
 *  - end()：OpMode 結束時停車（scheduler.reset() 不會呼叫指令的 end()，所以停車寫在這裡）
 *
 * 上機注意：
 *  - Foresight 參數還是暫定值（pedro/Constants），沒跑 ForesightTuner 前路線可能跟不準、會晃
 *  - 車子要擺在 AutoPaths.start（57.96, 8.4，航向 270°）；擺錯位置，Pedro 會以為自己在起點，整條路線一起偏
 *  - 每段最多跑 Constants.Auto.PATH_TIMEOUT_MS，超過就跳下一段
 *  - 第一次跑請有人守著 Driver Hub 的停止鍵
 */
@Autonomous(name = "Path Only Auto", group = "Command")
public class PathOnlyAuto extends CommandOpMode {

    private RobotContainer robot;
    private AutoPaths paths;
    private List<LynxModule> hubs;
    private final ElapsedTime loopClock = new ElapsedTime();

    @Override
    public void initialize() {
        // 清掉上一次自動留下的位姿；這次的自動會在 run() 重新存
        PoseStorage.clear();

        // false：不綁搖桿與按鍵，底盤只聽 FollowPathCommand
        robot = new RobotContainer(hardwareMap, telemetry, gamepad1, gamepad2, false);

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // 視覺先關：FieldTransform 的旋轉角還沒上機確認，避免錯誤的修正把位姿拉歪
        if (robot.vision != null) robot.vision.setEnabled(false);

        paths = new AutoPaths();

        // 起始位姿設成路線起點（PoseFactory 已經把 270° 轉成弧度）
        Pose start = paths.start;
        robot.poseEstimator.setPose(new Pose2d(start.x(), start.y(), start.heading()));
    }

    @Override
    public void preRun() {
        // 按下 START 後才開始跟路徑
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

        // 每圈都存，OpMode 結束時留下的就是最後的位姿
        PoseStorage.save(robot.poseEstimator.getPose());

        telemetry.addData("loop ms", loopClock.milliseconds());
        loopClock.reset();
        telemetry.update();
    }

    @Override
    public void end() {
        Follower follower = robot.poseEstimator.getFollower();
        if (follower != null) follower.stop();
    }

    /** 跟一段路徑；超過 PATH_TIMEOUT_MS 會被中斷（FollowPathCommand.end(true) 會停車），再接下一段 */
    private Command follow(Path path) {
        return new FollowPathCommand(robot.poseEstimator, robot.drive, path)
                .withTimeout(Constants.Auto.PATH_TIMEOUT_MS);
    }
}
