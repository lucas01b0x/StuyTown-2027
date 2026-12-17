package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

// This is a simple auton where the bot shoots the preload and drives towards the loading zone

@Autonomous(name = "LoadingParkAuto", group = "Auto")
public class LoadingParkAuto extends LinearOpMode {
    Robot robot;

    // Autonomous timing
    private static final double AUTO_TIMEOUT_SECONDS = 29.0;

    // Timers
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();

    // Autonomous states
    private enum AutoState {
        LOADING_ZONE_PARK,
        COMPLETE
    }
    private AutoState currentState = AutoState.LOADING_ZONE_PARK;

    @Override
    public void runOpMode() {
        robot = new Robot();

        robot.init(hardwareMap);

        // Ensure mechanisms start stopped
        robot.stopAllMotorsAndMechanisms();
        robot.setCurrentPlowState(Robot.PlowState.STOWING);
        robot.runPlow();
        robot.resetIMUYaw();

        telemetry.addLine("Autonomous initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            robot.stopAllMotorsAndMechanisms();
            return;
        }

        // Reset everything at beginning of auton
        currentState = AutoState.LOADING_ZONE_PARK;
        autoTimer.reset();
        stateTimer.reset();

        while (opModeIsActive()) {
            // Stops before the 30-second limit
            if (autoTimer.seconds() >= AUTO_TIMEOUT_SECONDS) {
                currentState = AutoState.COMPLETE;
            }

            robot.runIntake();
            // For now, plow is always stow
            robot.setCurrentPlowState(Robot.PlowState.STOWING);
            robot.runPlow();

            switch (currentState) {
                case LOADING_ZONE_PARK:
                    robot.setCurrentIntakeState(Robot.IntakeState.INTAKING);
                    if (stateTimer.seconds() < 1) {
                        robot.fieldCentricDrive(0.3, 0, 0);
                    } else {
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