package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.Locale;

/**
 * Tells the turret which angle it was placed at before the match. It does not move the turret.
 * Add it at the start of a route, next to SetInitialPoseCommand and before PrepareShotCommand.
 * The angle is relative to the robot, so it is the same for both alliances (don't use h()).
 */
public class SetInitialTurretAngleCommand extends CommandBase {

    private final double angleDegrees;

    /**
     * @param angleDegrees 0 = robot's front, positive = right, negative = left (-180 to 180).
     */
    public SetInitialTurretAngleCommand(double angleDegrees) {
        this.angleDegrees = angleDegrees;
    }

    @Override
    public void start(Drivetrain drivetrain, Intake intake, Shooter shooter, Turret turret) {
        log(getName(), String.format(Locale.US, "Setting turret angle to %.1f (was reading %.1f).",
                angleDegrees, turret.getTurretPosition()));
        turret.setInitialPosition(angleDegrees);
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
