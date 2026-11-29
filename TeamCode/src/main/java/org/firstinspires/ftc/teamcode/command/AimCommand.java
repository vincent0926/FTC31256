package org.firstinspires.ftc.teamcode.command;

import com.seattlesolvers.solverslib.command.CommandBase;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/** 瞄準：開始時進入 AIMING，結束（或被取消）時回到 IDLE。停飛輪、砲台回正由 Superstructure 在 IDLE 時處理 */
public class AimCommand extends CommandBase {

    private final Superstructure superstructure;

    public AimCommand(Superstructure superstructure) {
        this.superstructure = superstructure;
        addRequirements(superstructure);
    }

    @Override
    public void initialize() {
        superstructure.setState(Superstructure.State.AIMING);
    }

    @Override
    public void end(boolean interrupted) {
        superstructure.setState(Superstructure.State.IDLE);
        // 停飛輪交給 Superstructure 的 IDLE 處理，這裡不重複控制飛輪
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
