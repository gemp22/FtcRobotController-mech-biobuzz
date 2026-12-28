package org.firstinspires.ftc.teamcode.commands;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.Locale;

/**
 * Waits until both flywheels are at speed and the turret is on target, and have stayed that way
 * for a short time. Use after PrepareShotCommand.
 * If the timeout is reached, the sequence continues anyway.
 */
public class WaitForShotReadyCommand extends CommandBase {

    private static final double RPM_TOLERANCE = 100.0; // Tune on the robot
    // The turret can report "on target" for a moment before it starts tracking, so require a hold.
    private static final double HOLD_SECONDS = 0.15;

    private final double timeoutSeconds;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime readyTimer = new ElapsedTime();

    private Shooter shooter;
    private Turret turret;
    private boolean heldReady = false;

    /**
     * @param timeoutSeconds The maximum time to wait before continuing anyway.
     */
    public WaitForShotReadyCommand(double timeoutSeconds) {
        this.timeoutSeconds = timeoutSeconds;
    }

    /**
     * Default constructor with a 2-second timeout.
     */
    public WaitForShotReadyCommand() {
        this(2.0);
    }

    @Override
    public void start(Drivetrain drivetrain, Intake intake, Shooter shooter, Turret turret) {
        this.shooter = shooter;
        this.turret = turret;
        heldReady = false;
        timer.reset();
        readyTimer.reset();
        log(getName(), String.format(Locale.US, "Waiting for flywheels and turret (Timeout: %.1fs).", timeoutSeconds));
    }

    @Override
    public void update() {
        if (!isAtSpeed() || !turret.atTarget()) {
            readyTimer.reset();
        }
        heldReady = readyTimer.seconds() >= HOLD_SECONDS;
    }

    private boolean isAtSpeed() {
        double target1 = shooter.getShooter1TargetRPM();
        double target2 = shooter.getShooter2TargetRPM();
        return target1 > 0 && target2 > 0
                && Math.abs(shooter.getShooter1RPM() - target1) <= RPM_TOLERANCE
                && Math.abs(shooter.getShooter2RPM() - target2) <= RPM_TOLERANCE;
    }

    @Override
    public boolean isFinished() {
        return heldReady || timer.seconds() >= timeoutSeconds;
    }

    @Override
    public void end() {
        String state = String.format(Locale.US, "RPM %.0f/%.0f (target %.0f), turret on target: %b",
                shooter.getShooter1RPM(), shooter.getShooter2RPM(), shooter.getShooter1TargetRPM(), turret.atTarget());
        if (heldReady) {
            log(getName(), String.format(Locale.US, "Ready after %.2fs. %s", timer.seconds(), state));
        } else {
            logError(getName(), "Ended before the shot was ready. " + state);
        }
    }
}
