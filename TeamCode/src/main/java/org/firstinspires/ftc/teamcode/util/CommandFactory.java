package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.commands.*;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Factory class to instantiate Command objects from their string names and arguments.
 * Arguments match the constructor of each command. Scripts always use BLUE field coordinates:
 * field positions and field headings are converted here when the alliance is RED.
 * When you add a command to the commands package, add it here too so mission scripts can use it.
 * Paths are not created here: MissionExecutor builds FollowPathCommand from PATH: and P: lines.
 */
public class CommandFactory {

    /**
     * Creates a Command instance based on the provided class name and arguments.
     *
     * @param className The simple name of the command class.
     * @param argsString The raw arguments string from the mission script (e.g., "[1.0, 0.33]").
     * @param alliance The current alliance color for argument resolution.
     * @return A new Command instance.
     * @throws IllegalArgumentException If the command or arguments are invalid.
     */
    public static Command create(String className, String argsString, Alliance.Color alliance) {
        List<String> args = parseArgs(argsString);

        switch (className) {
            // --- Setup ---
            case "SetInitialPoseCommand": // [x, y, heading]
                requireArgs(className, args, 3);
                return new SetInitialPoseCommand(
                        resolveX(number(args, 0), alliance),
                        resolveY(number(args, 1), alliance),
                        resolveHeading(number(args, 2), alliance));

            case "SetInitialTurretAngleCommand": // [angle], relative to the robot, so not converted
                requireArgs(className, args, 1);
                return new SetInitialTurretAngleCommand(number(args, 0));

            // --- Intake ---
            case "IntakeCommand": // [power] or [intakePower, feederPower]
                requireArgs(className, args, 1, 2);
                return args.size() == 1
                        ? new IntakeCommand(number(args, 0))
                        : new IntakeCommand(number(args, 0), number(args, 1));

            case "SetIntakePositionCommand": // [UP], [MID] or [LOW]
                requireArgs(className, args, 1);
                return new SetIntakePositionCommand(Intake.IntakePosition.valueOf(parseEnumName(args.get(0))));

            case "SetWedgePositionCommand": // [BOTTOM], [MIDDLE] or [TOP], or [position, timeout] to wait for it
                requireArgs(className, args, 1, 2);
                Intake.LiftState wedgePosition = Intake.LiftState.valueOf(parseEnumName(args.get(0)));
                return args.size() == 1
                        ? new SetWedgePositionCommand(wedgePosition)
                        : new SetWedgePositionCommand(wedgePosition, number(args, 1));

            case "AutoIntakeCommand": // [heading] or [heading, canScan, searchTimeout, blindDriveInches, maxTotalDistance]
                requireArgs(className, args, 1, 5);
                double startHeading = resolveHeading(number(args, 0), alliance);
                return args.size() == 1
                        ? new AutoIntakeCommand(startHeading)
                        : new AutoIntakeCommand(startHeading, Boolean.parseBoolean(args.get(1)),
                                number(args, 2), number(args, 3), number(args, 4));

            // --- Shooting ---
            case "PrepareShotCommand": // [POLLEN] or [NECTAR]
                requireArgs(className, args, 1);
                return new PrepareShotCommand(PrepareShotCommand.Ammo.valueOf(parseEnumName(args.get(0))));

            case "WaitForShotReadyCommand": // [] or [timeout]
                requireArgs(className, args, 0, 1);
                return args.isEmpty() ? new WaitForShotReadyCommand() : new WaitForShotReadyCommand(number(args, 0));

            case "ShootCommand": // [] or [minSeconds, maxSeconds]
                requireArgs(className, args, 0, 2);
                return args.isEmpty() ? new ShootCommand() : new ShootCommand(number(args, 0), number(args, 1));

            case "StopShooterCommand": // []
                requireArgs(className, args, 0);
                return new StopShooterCommand();

            // --- Waiting and ending ---
            case "WaitCommand": // [seconds]
                requireArgs(className, args, 1);
                return new WaitCommand(number(args, 0));

            case "WaitForDrivetrainCommand": // []
                requireArgs(className, args, 0);
                return new WaitForDrivetrainCommand();

            case "WaitForTurretAimCommand": // [] or [timeout]
                requireArgs(className, args, 0, 1);
                return args.isEmpty() ? new WaitForTurretAimCommand() : new WaitForTurretAimCommand(number(args, 0));

            case "EndCommand": // []
                requireArgs(className, args, 0);
                return new EndCommand();

            default:
                throw new IllegalArgumentException("Unknown Command class: " + className);
        }
    }

    /**
     * Checks that the script gave one of the allowed numbers of arguments.
     */
    private static void requireArgs(String className, List<String> args, int... allowedCounts) {
        for (int count : allowedCounts) {
            if (args.size() == count) return;
        }
        throw new IllegalArgumentException(className + " got " + args.size()
                + " arguments, expected " + Arrays.toString(allowedCounts));
    }

    private static double number(List<String> args, int index) {
        return Double.parseDouble(args.get(index));
    }

    /**
     * Parses the arguments string into a list of strings.
     * Expected format: "[arg1, arg2, ...]"
     */
    private static List<String> parseArgs(String argsString) {
        List<String> result = new ArrayList<>();
        if (argsString == null || argsString.isEmpty()) return result;

        String clean = argsString.trim();
        if (clean.startsWith("[") && clean.endsWith("]")) {
            clean = clean.substring(1, clean.length() - 1);
        }

        if (clean.isEmpty()) return result;

        String[] parts = clean.split(",");
        for (String part : parts) {
            result.add(part.trim());
        }
        return result;
    }

    /**
     * Mirrors the X coordinate based on the current alliance.
     */
    private static double resolveX(double x, Alliance.Color alliance) {
        return (alliance == Alliance.Color.RED) ? -x : x;
    }

    /**
     * Mirrors the Y coordinate based on the current alliance.
     */
    private static double resolveY(double y, Alliance.Color alliance) {
        return (alliance == Alliance.Color.RED) ? -y : y;
    }

    /**
     * Rotates an absolute field heading by 180 degrees for RED. Matches h() in AutoSequenceFactory.
     */
    private static double resolveHeading(double heading, Alliance.Color alliance) {
        return (alliance == Alliance.Color.RED) ? AngleUnit.normalizeDegrees(heading + 180.0) : heading;
    }

    /**
     * Extracts the enum name from a potentially fully qualified string.
     * E.g., "Intake.IntakePosition.LOW" -> "LOW"
     */
    private static String parseEnumName(String arg) {
        if (arg == null) return null;
        int lastDot = arg.lastIndexOf('.');
        if (lastDot != -1) {
            return arg.substring(lastDot + 1).toUpperCase();
        }
        return arg.toUpperCase();
    }
}
