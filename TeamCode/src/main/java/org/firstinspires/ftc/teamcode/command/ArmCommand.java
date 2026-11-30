package org.firstinspires.ftc.teamcode.command;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystem.ArmSubsystem;

public class ArmCommand extends CommandBase {

    private final ArmSubsystem arm;
    private final double targetDeg;

    public ArmCommand(ArmSubsystem arm, double targetDeg){
        this.arm = arm;
        this.targetDeg = targetDeg;
        addRequirements(arm);
    }
    @Override
    public void initialize() {
        arm.setAngleDeg(targetDeg);
    }

    @Override
    public boolean isFinished() {
        // 等到經過 SETTLE_MS 穩定時間後，此指令才算完成
        return arm.atTarget();
    }
}
