package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Turns the flywheels off and finishes immediately. PrepareShotCommand turns them back on.
 */
public class StopShooterCommand extends CommandBase {

    @Override
    public void start(Drivetrain drivetrain, Intake intake, Shooter shooter, Turret turret) {
        log(getName(), "Turning the flywheels off.");
        // Turn it off first, or the auto RPM modes spin it back up on the next update
        shooter.setShooterState(Shooter.ShooterState.OFF);
        shooter.stop();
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
        // Nothing to clean up.
    }
}
