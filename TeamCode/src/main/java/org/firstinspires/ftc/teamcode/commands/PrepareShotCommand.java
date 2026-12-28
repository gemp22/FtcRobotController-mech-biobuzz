package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Spins up the flywheels and starts aiming the turret at the alliance's hive, then finishes
 * immediately so the robot can keep driving while it gets ready.
 * RPM, hood and turret angle keep following the robot's position until StopShooterCommand.
 * Needs a correct field pose, so add it after SetInitialPoseCommand.
 */
public class PrepareShotCommand extends CommandBase {

    public enum Ammo {
        POLLEN,
        NECTAR
    }

    private final Ammo ammo;

    /**
     * @param ammo The type of ball to shoot, which selects the RPM and hood table.
     */
    public PrepareShotCommand(Ammo ammo) {
        this.ammo = ammo;
    }

    @Override
    public void start(Drivetrain drivetrain, Intake intake, Shooter shooter, Turret turret) {
        log(getName(), "Preparing to shoot " + ammo + " at the " + shooter.getAlliance() + " hive.");

        shooter.setShooterState(Shooter.ShooterState.ON);
        if (ammo == Ammo.NECTAR) {
            shooter.setShootNectar(shooter.getAlliance());
        } else {
            shooter.setShootPollen(shooter.getAlliance());
        }
        // The auto modes skip RPM changes under 50, so send the stored target to the motors first.
        // Otherwise the flywheels stay off when the first target is close to the stored one.
        shooter.setTargetRPMs(shooter.getShooter1TargetRPM(), shooter.getShooter2TargetRPM());

        turret.startOdoTracking();
    }

    @Override
    public void update() {
        // The subsystems do the work in their own update().
    }

    @Override
    public boolean isFinished() {
        return true;
    }

    @Override
    public void end() {
        // Nothing to clean up. The shooter and turret stay active on purpose.
    }
}
