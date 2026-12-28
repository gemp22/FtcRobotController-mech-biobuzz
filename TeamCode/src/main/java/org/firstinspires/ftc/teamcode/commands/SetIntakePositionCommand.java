package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Moves the intake to UP, MID or LOW and finishes immediately, without waiting for the servo.
 * LOW also turns the intake roller on; UP and MID turn it off. The feeder is not changed.
 */
public class SetIntakePositionCommand extends CommandBase {

    private final Intake.IntakePosition position;

    public SetIntakePositionCommand(Intake.IntakePosition position) {
        this.position = position;
    }

    @Override
    public void start(Drivetrain drivetrain, Intake intake, Shooter shooter, Turret turret) {
        log(getName(), "Moving the intake to " + position);
        intake.setIntakeState(position);
    }

    @Override
    public void update() {
        // Nothing to do.
    }

    @Override
    public boolean isFinished() {
        return true;
    }

    @Override
    public void end() {
        // No cleanup required.
    }
}
