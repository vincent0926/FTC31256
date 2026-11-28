package org.firstinspires.ftc.teamcode.command;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;

import java.util.function.DoubleSupplier;

public class DriveCommand extends CommandBase {

    private final DriveSubsystem drive;
    private final DoubleSupplier strafe, forward, turn;

    public DriveCommand(DriveSubsystem drive,
                        DoubleSupplier strafe,
                        DoubleSupplier forward,
                        DoubleSupplier turn) {
        this.drive = drive;
        this.strafe = strafe;
        this.forward = forward;
        this.turn = turn;

        addRequirements(drive);
    }


    @Override
    public void execute() {
        drive.drive(strafe.getAsDouble(), forward.getAsDouble(), turn.getAsDouble());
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