package org.firstinspires.ftc.teamcode.commands;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.Locale;

/**
 * Feeds balls into the flywheels until the feeder is empty or the maximum time is reached.
 * Use after WaitForShotReadyCommand.
 * The feeder beams take 0.5s to report clear, so this ends about 0.5s after the last ball.
 */
public class ShootCommand extends CommandBase {

    private final double minSeconds;
    private final double maxSeconds;
    private final ElapsedTime timer = new ElapsedTime();

    private Intake intake;

    /**
     * @param minSeconds Always feed for at least this long, so balls that have not reached a beam yet are not left behind.
     * @param maxSeconds Stop feeding after this long even if a beam is still blocked.
     */
    public ShootCommand(double minSeconds, double maxSeconds) {
        this.minSeconds = minSeconds;
        this.maxSeconds = maxSeconds;
    }

    /**
     * Default constructor: at least 1 second, at most 4 seconds.
     */
    public ShootCommand() {
        this(1.0, 4.0);
    }

    @Override
    public void start(Drivetrain drivetrain, Intake intake, Shooter shooter, Turret turret) {
        this.intake = intake;
        timer.reset();
        intake.shoot(true);
        log(getName(), String.format(Locale.US, "Feeding (Min: %.1fs, Max: %.1fs).", minSeconds, maxSeconds));
    }

    @Override
    public void update() {
        // The intake runs the feeder in its own update().
    }

    private boolean isFeederEmpty() {
        return !intake.topBeamBroken() && !intake.bottomBeamBroken();
    }

    @Override
    public boolean isFinished() {
        double elapsed = timer.seconds();
        return elapsed >= maxSeconds || (elapsed >= minSeconds && isFeederEmpty());
    }

    @Override
    public void end() {
        intake.shoot(false);
        log(getName(), String.format(Locale.US, "Stopped feeding after %.2fs. Feeder empty: %b", timer.seconds(), isFeederEmpty()));
    }
}
