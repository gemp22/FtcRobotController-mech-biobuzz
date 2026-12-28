package org.firstinspires.ftc.teamcode.commands;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.FlowerWedge;

import java.util.Locale;

/**
 * Moves the wedge to BOTTOM, MIDDLE or TOP.
 * Without a timeout it finishes immediately and the wedge keeps moving during the next commands.
 * With a timeout it waits until the wedge arrives, or continues anyway when the time runs out.
 * The wedge must be fully down when the OpMode is initialized, because that height counts as 0.
 */
public class SetWedgePositionCommand extends CommandBase {

    private final Intake.LiftState position;
    private final double timeoutSeconds;
    private final ElapsedTime timer = new ElapsedTime();

    private FlowerWedge wedge;

    /**
     * Starts moving the wedge without waiting for it.
     */
    public SetWedgePositionCommand(Intake.LiftState position) {
        this(position, 0.0);
    }

    /**
     * @param position BOTTOM, MIDDLE or TOP.
     * @param timeoutSeconds The maximum time to wait for the wedge to arrive. 0 = don't wait.
     */
    public SetWedgePositionCommand(Intake.LiftState position, double timeoutSeconds) {
        if (position == Intake.LiftState.MANUAL) {
            throw new IllegalArgumentException("SetWedgePositionCommand needs BOTTOM, MIDDLE or TOP");
        }
        this.position = position;
        this.timeoutSeconds = timeoutSeconds;
    }

    @Override
    public void start(Drivetrain drivetrain, Intake intake, Shooter shooter, Turret turret) {
        wedge = intake.getWedgeController();
        intake.setWedgeState(position);
        timer.reset();
        log(getName(), "Moving the wedge to " + position);
    }

    @Override
    public void update() {
        // Nothing to do. Intake.update() moves the wedge.
    }

    /**
     * Compares positions directly, because FlowerWedge.atTarget() is true for a moment after a new target is set.
     */
    private boolean hasArrived() {
        int error = wedge.getTargetPosition() - wedge.getLiftPosition();
        return Math.abs(error) <= FlowerWedge.TOLERANCE
                || (error < 0 && wedge.isBottomLimitPressed())
                || (error > 0 && wedge.isTopLimitPressed());
    }

    @Override
    public boolean isFinished() {
        return timeoutSeconds <= 0 || hasArrived() || timer.seconds() >= timeoutSeconds;
    }

    @Override
    public void end() {
        if (timeoutSeconds <= 0) return;
        String state = String.format(Locale.US, "after %.2fs at %d (target %d)",
                timer.seconds(), wedge.getLiftPosition(), wedge.getTargetPosition());
        if (hasArrived()) {
            log(getName(), "Wedge arrived " + state);
        } else {
            logError(getName(), "Ended before the wedge arrived, " + state);
        }
    }
}
