package org.firstinspires.ftc.teamcode.command;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.localization.PoseEstimator;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;

/**
 * 跟一段 Pedro 路徑，走完就結束。
 * 只下指令：follower.update() 仍然只在 PoseEstimator.periodic() 呼叫，這裡不呼叫。
 *
 * 占用 DriveSubsystem：跟路徑期間，底盤的預設指令（搖桿 DriveCommand）會被暫停，
 * 否則它每圈呼叫 follower.manual(...) 會把 Follower 從 FOLLOW 切回 MANUAL，路徑就被蓋掉。
 *
 * 結束判斷用 following()（是否還在 FOLLOW 模式），不用 isBusy()：
 * 路徑走完後 Pedro 預設會進 HOLD 守住終點，HOLD 時 isBusy() 可能一直是 true，指令就永遠不會結束。
 */
public class FollowPathCommand extends CommandBase {

    private final PoseEstimator poseEstimator;
    private final Path path;

    public FollowPathCommand(PoseEstimator poseEstimator, DriveSubsystem drive, Path path) {
        this.poseEstimator = poseEstimator;
        this.path = path;
        addRequirements(drive);
    }

    @Override
    public void initialize() {
        Follower follower = poseEstimator.getFollower();
        if (follower != null) follower.follow(path);
    }

    @Override
    public boolean isFinished() {
        Follower follower = poseEstimator.getFollower();
        return follower == null || !follower.following();
    }

    @Override
    public void end(boolean interrupted) {
        // 正常走完：不動它，Pedro 會守住終點（HOLD），射擊時車子不會被撞歪
        // 被中斷（例如 withTimeout 逾時、被別的指令搶走 drive）：停車
        // 注意：OpMode 停止時 scheduler.reset() 不會呼叫這裡，停車要寫在 OpMode 的 end()
        Follower follower = poseEstimator.getFollower();
        if (interrupted && follower != null) follower.stop();
    }
}
