package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Teleop", group = "Teleop")
public class Teleop extends OpMode {

    // Our robot object will handle all operations with hardware.
    // This Teleop class will only manage telemetry and controller input
    Robot robot;
    FtcDashboard dashboard;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init() {
        robot = new Robot();
        robot.init(hardwareMap);

        dashboard = FtcDashboard.getInstance();
        // telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        /*
         * Tell the driver that initialization is complete.
         */
        telemetry.addData("Status", "Initialized");
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop() {
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start() {
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop() {
        // === DRIVING ===
        // Reset imu Yaw if collision or disconnection causes imu error
        if (gamepad1.share) {
            robot.resetIMUYaw();
        }

        // Joystick y is inverted on the gamepad, positive should be upwards, but it's not
        robot.fieldCentricDrive(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);

        // === SHOOTER ===
        if (gamepad1.left_trigger_pressed) {
            // Reverse
            robot.setCurrentShooterState(Robot.ShooterState.REVERSE);
        } else {
            // Shooting
            robot.setCurrentShooterState(Robot.ShooterState.SHOOTING);
        }
        robot.runShooter();

        // === PLOW ===
        // Change State
        if (gamepad1.triangle) {
            robot.setCurrentPlowState(Robot.PlowState.STOWING);
        } else if (gamepad1.cross) {
            robot.setCurrentPlowState(Robot.PlowState.DEPLOYING);
        } else if (robot.getCurrentPlowState() == Robot.PlowState.DEPLOYING) {
            // If button not pressed, switch to lower power hold
            robot.setCurrentPlowState(Robot.PlowState.DEPLOY_HOLD);
        } else if (robot.getCurrentPlowState() == Robot.PlowState.STOWING) {
            // If button not pressed, switch to lower power hold
            robot.setCurrentPlowState(Robot.PlowState.STOW_HOLD);
        }
        robot.runPlow();

        // === INTAKE ===
        // Change State
        if (gamepad1.left_bumper) {
            // Shooting
            robot.setCurrentIntakeState(Robot.IntakeState.INTAKING);
        } else if (gamepad1.right_bumper) {
            // Intaking
            robot.setCurrentIntakeState(Robot.IntakeState.INTAKING);
        } else if (gamepad1.right_trigger_pressed) {
            // Outtaking
            robot.setCurrentIntakeState(Robot.IntakeState.OUTTAKING);
        } else {
            // Stop
            robot.setCurrentIntakeState(Robot.IntakeState.STOP);
        }
        robot.runIntake();

        // === INDEXER ===
        if (gamepad1.left_bumper) {
            // Shooting
            robot.setCurrentIndexerState(Robot.IndexerState.FEED);
        } else if (robot.getCurrentIntakeState() == Robot.IntakeState.INTAKING) {
            // Intaking
            robot.setCurrentIndexerState(Robot.IndexerState.FEED_SLOW);
        } else if (robot.getCurrentIntakeState() == Robot.IntakeState.OUTTAKING) {
            // Outtaking
            robot.setCurrentIndexerState(Robot.IndexerState.REVERSE);
        } else {
            // Stop
            robot.setCurrentIndexerState(Robot.IndexerState.STOP);
        }
        robot.runIndexer();

        // === DRIVER STATION TELEMETRY INFO ===
        telemetry.addData("Joysticks", "left x (%.2f), left y (%.2f)", gamepad1.left_stick_x, gamepad1.left_stick_y);
        telemetry.addData("Front Drive", "left font (%.2f), right font (%.2f)", robot.getLeftFrontDrivePower(), robot.getRightFrontDrivePower());
        telemetry.addData("Back Drive", "left back (%.2f), right back (%.2f)", robot.getLeftBackDrivePower(), robot.getRightBackDrivePower());
        telemetry.addData("IMU Yaw", "imu yaw radians (%.2f)", robot.getIMUYawRadians());
        telemetry.addData("Plow State", "plow state (%s)", robot.getCurrentPlowStateAsString());
        telemetry.addData("Intake State", "intake state (%s)", robot.getCurrentIntakeStateAsString());
        telemetry.addData("Shooter State", "shooter state (%s)", robot.getCurrentShooterStateAsString());
        telemetry.addData("Shooter Velocities", "top velocity (%.2f), bottom velocity (%.2f)", robot.getTopShooterVelocity(), robot.getBottomShooterVelocity());
        telemetry.addData("Shooter Current", "top current (%.2f), bottom current (%.2f)", robot.getTopShooterCurrent(), robot.getBottomShooterCurrent());
        // === FTC DASHBOARD PACKETS ===
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Shooter Bottom Velocity", robot.getBottomShooterVelocity());
        packet.put("Shooter Top Velocity", robot.getTopShooterVelocity());
        packet.put("Shooter Bottom Current", robot.getBottomShooterCurrent());
        packet.put("Shooter Top Current", robot.getTopShooterCurrent());
        dashboard.sendTelemetryPacket(packet);
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop() {
        robot.setCurrentIntakeState(Robot.IntakeState.STOP);
        robot.setCurrentPlowState(Robot.PlowState.STOP);
    }
}