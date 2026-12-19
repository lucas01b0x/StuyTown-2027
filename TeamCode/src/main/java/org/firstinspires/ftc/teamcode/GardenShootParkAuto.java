package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

// This is a simple auton where the bot shoots the preload and drives towards the loading zone

@Autonomous(name = "GardenShootParkAuto", group = "Auto")
public class GardenShootParkAuto extends LinearOpMode {
    Robot robot;

    // Autonomous timing
    private static final double AUTO_TIMEOUT_SECONDS = 29.0;

    // Timers
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();

    // Autonomous states
    private enum AutoState {
        SPIN_UP,
        SHOOT_PRELOAD,
        DRIVE_GARDEN,
        LOADING_ZONE_PARK,
        COMPLETE
    }
    private AutoState currentState = AutoState.DRIVE_GARDEN;

    @Override
    public void runOpMode() {
        robot = new Robot();

        robot.init(hardwareMap);

        // Ensure mechanisms start stopped
        robot.stopAllMotorsAndMechanisms();
        robot.resetIMUYaw();

        telemetry.addLine("Autonomous initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            robot.stopAllMotorsAndMechanisms();
            return;
        }

        // Reset everything at beginning of auton
        currentState = AutoState.SPIN_UP;
        autoTimer.reset();
        stateTimer.reset();

        while (opModeIsActive()) {
            // Stops before the 30-second limit
            if (autoTimer.seconds() >= AUTO_TIMEOUT_SECONDS) {
                currentState = AutoState.COMPLETE;
            }

            robot.runShooter();
            robot.runIndexer();
            robot.runIntake();
            // For now, plow is always stow
            robot.setCurrentPlowState(Robot.PlowState.STOW_HOLD);
            robot.runPlow();

            switch (currentState) {
                case SPIN_UP:
                    robot.setCurrentShooterState(Robot.ShooterState.SHOOTING);
                    if (robot.bottomShooterVelocityAboveMin() && robot.topShooterVelocityAboveMin()) {
                        stateTimer.reset();
                        currentState = AutoState.SHOOT_PRELOAD;
                    }
                    break;

                case SHOOT_PRELOAD:
                    // Keep wheel at shooting speed
                    robot.setCurrentShooterState(Robot.ShooterState.SHOOTING);
                    robot.setCurrentIndexerState(Robot.IndexerState.FEED);
                    robot.setCurrentIntakeState(Robot.IntakeState.INTAKING);

                    if (stateTimer.seconds() >= 2) {
                        stateTimer.reset();
                        currentState = AutoState.DRIVE_GARDEN;
                    }
                    break;

                case DRIVE_GARDEN:
                    robot.setCurrentShooterState(Robot.ShooterState.STOP);
                    robot.setCurrentIntakeState(Robot.IntakeState.INTAKING);
                    robot.setCurrentIndexerState(Robot.IndexerState.FEED_SLOW);
                    if (stateTimer.seconds() < 1) {
                        robot.fieldCentricDrive(-0.3, -0.5, 0);
                    } else if (stateTimer.seconds() >= 1 && stateTimer.seconds() < 2) {
                        robot.fieldCentricDrive(0.5, -0.6, 0);
                    } else if (stateTimer.seconds() >= 2 && stateTimer.seconds() < 3) {
                        robot.fieldCentricDrive(0, -0.3, 0);
                    } else if (stateTimer.seconds() >= 3) {
                        stateTimer.reset();
                        currentState = AutoState.LOADING_ZONE_PARK;
                    }
                    break;

                case LOADING_ZONE_PARK:
                    robot.setCurrentShooterState(Robot.ShooterState.STOP);
                    robot.setCurrentIntakeState(Robot.IntakeState.INTAKING);
                    robot.setCurrentIndexerState(Robot.IndexerState.FEED_SLOW);
                    if (stateTimer.seconds() < 1) {
                        robot.fieldCentricDrive(-0.5, 0.4, 0);
                    } else if (stateTimer.seconds() >= 1 && stateTimer.seconds() < 2) {
                        robot.fieldCentricDrive(-1, -0.7, 0);
                    } else if (stateTimer.seconds() >= 2 && stateTimer.seconds() < 3) {
                        robot.fieldCentricDrive(0, 0, 0);
                    } else if (stateTimer.seconds() >= 3) {
                        stateTimer.reset();
                        currentState = AutoState.COMPLETE;
                    }
                    break;
            }

            telemetry.addData("State", currentState);
            telemetry.addData(
                    "Autonomous Time",
                    "%.2f", autoTimer.seconds());
            telemetry.update();

            // Exit once the autonomous routine is complete
            if (currentState == AutoState.COMPLETE) {
                robot.stopAllMotorsAndMechanisms();
                break;
            }
        }

        // Final safety stop
        robot.stopAllMotorsAndMechanisms();
    }
}