package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * A command that allows for controlling intake and feeder motor powers directly.
 */
public class IntakeCommand extends CommandBase {

    private final double intakePower;
    private final double feederPower;

    public IntakeCommand(double intakePower, double feederPower) {
        this.intakePower = intakePower;
        this.feederPower = feederPower;
    }

    public IntakeCommand(double power) {
        this(power, power);
    }

    @Override
    public void start(Drivetrain drivetrain, Intake intake, Shooter shooter, Turret turret) {
        if (intake != null) {
            log(getName(), "Setting intake power: " + intakePower + ", feeder power: " + feederPower);
            intake.setPowers(intakePower, feederPower);
        } else {
            logError(getName(), "Intake subsystem is null! Cannot set power.");
        }
    }

    @Override
    public void update() {
    }

    @Override
    public boolean isFinished() {
        return true;
    }

    @Override
    public void end() {
    }
}
