package org.firstinspires.ftc.teamcode.command;

import com.seattlesolvers.solverslib.command.CommandBase;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import java.util.function.DoubleSupplier;

public class DriveCommand extends CommandBase {

    private final DriveSubsystem drive;
    private final DoubleSupplier forward, strafe, turn;

    public DriveCommand(DriveSubsystem drive,
                        DoubleSupplier forward,
                        DoubleSupplier strafe,
                        DoubleSupplier turn) {
        this.drive = drive;
        this.forward = forward;
        this.strafe = strafe;
        this.turn = turn;
        addRequirements(drive);
    }

    @Override
    public void execute() {
        drive.drive(forward.getAsDouble(),
                strafe.getAsDouble(),
                turn.getAsDouble());
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}