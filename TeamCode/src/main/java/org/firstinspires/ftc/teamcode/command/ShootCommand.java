package org.firstinspires.ftc.teamcode.command;

import com.seattlesolvers.solverslib.command.CommandBase;
import org.firstinspires.ftc.teamcode.subsystem.OrbitSubsystem;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/** 按住發射：readyToShoot() 為 true 才送球，否則暫停送球；放開就停 */
public class ShootCommand extends CommandBase {

    private final Superstructure superstructure;
    private final OrbitSubsystem feeder;

    public ShootCommand(Superstructure superstructure, OrbitSubsystem feeder) {
        this.superstructure = superstructure;
        this.feeder = feeder;
        // 只占用送球；瞄準由 AimCommand 負責，這裡只讀狀態
        addRequirements(feeder);
    }

    @Override
    public void execute() {
        if (superstructure.readyToShoot()) {
            feeder.in();
        } else {
            feeder.stop();
        }
    }

    @Override
    public void end(boolean interrupted) {
        feeder.stop();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
