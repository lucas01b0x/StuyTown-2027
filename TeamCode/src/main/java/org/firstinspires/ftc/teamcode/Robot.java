package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * For now the reason we have a Robot class is to prevent duplicate code between our Autons and Teleop classes
 * So instead of copying and pasting code between both, we just make a Team37244Robot object
 */
public class Robot {

    // === Declare OpMode Members ===
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotor intake = null;
    private DcMotor indexer = null;
    private DcMotorEx topShooter = null;
    private DcMotorEx bottomShooter = null;
    private CRServo leftPlowServo = null;
    private CRServo rightPlowServo = null;
    private IMU imu = null;

    private final double TOP_SHOOTER_TARGET_VELOCITY = 1800;
    private final double TOP_SHOOTER_MIN_VELOCITY = 1750;
    private final double TOP_SHOOTER_P = 40;
//    private final double TOP_SHOOTER_P = 12;
    private final double TOP_SHOOTER_I = 0;
    private final double TOP_SHOOTER_D = 0;
    private final double TOP_SHOOTER_F = 15.5;
    private final int BOTTOM_SHOOTER_TARGET_VELOCITY = 750;
    private final double BOTTOM_SHOOTER_MIN_VELOCITY = 700;
    private final double BOTTOM_SHOOTER_P = 60;
//    private final double BOTTOM_SHOOTER_P = 12;
    private final double BOTTOM_SHOOTER_I = 0;
    private final double BOTTOM_SHOOTER_D = 0;
    private final double BOTTOM_SHOOTER_F = 17.3;

    /*
     * These four variables store the power we need to apply to the motors. In other cases, we may
     * choose to declare these variables inside the mecanumDrive() function, instead we declare them
     * here so that we can access them in our main loop for telemetry.
     */
    private double leftFrontDrivePower;
    private double rightFrontDrivePower;
    private double leftBackDrivePower;
    private double rightBackDrivePower;

    // === MOTOR POWER CONSTANTS ===
    final double INDEXER_FEED_POWER = 1;
    final double INDEXER_FEED_SLOW_POWER = 0.4;
    final double INDEXER_REVERSE_POWER = -1;
    final double INTAKE_POWER = 1;
    final double OUTTAKE_POWER = -1;
    final double PLOW_DEPLOYING_POWER = 0.8;
    final double PLOW_DEPLOY_HOLD_POWER = 0.1;
    final double PLOW_STOWING_POWER = -0.8;
    final double PLOW_STOW_HOLD_POWER = -0.8;

    // === STATES ===
    public enum PlowState {
        STOWING,
        DEPLOYING,
        STOW_HOLD,
        DEPLOY_HOLD,
        STOP
    }
    private PlowState currentPlowState = PlowState.STOWING;

    public enum IntakeState {
        INTAKING,
        OUTTAKING,
        STOP
    }
    private IntakeState currentIntakeState = IntakeState.STOP;

    public enum IndexerState {
        FEED,
        FEED_SLOW,
        REVERSE,
        STOP
    }
    private IndexerState currentIndexerState = IndexerState.STOP;

    public enum ShooterState {
        SHOOTING,
        REVERSE,
        STOP
    }
    private ShooterState currentShooterState = ShooterState.STOP;

    /**
     * Initialize robot. Should be called in init() of OpMode class
     */
    public void init(HardwareMap hwMap) {

        /*
         * Initialize the hardware variables. Note that the strings used here as parameters
         * to 'get' must correspond to the names assigned during the robot configuration
         * step.
         */
        leftFrontDrive = hwMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hwMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hwMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hwMap.get(DcMotor.class, "right_back_drive");
        intake = hwMap.get(DcMotor.class, "intake");
        indexer = hwMap.get(DcMotor.class, "indexer");
        topShooter = hwMap.get(DcMotorEx.class, "top_shooter");
        bottomShooter = hwMap.get(DcMotorEx.class, "bottom_shooter");
        leftPlowServo = hwMap.get(CRServo.class, "left_plow");
        rightPlowServo = hwMap.get(CRServo.class, "right_plow");

        /*
         * To drive forward, most robots need the motor on one side to be reversed,
         * because the axles point in opposite directions. Pushing the left stick forward
         * MUST make robot go forward. So adjust these two lines based on your first test drive.
         * Note: The settings here assume direct drive on left and right wheels. Gear
         * Reduction or 90 Deg drives may require direction flips
         */
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        /*
         * Setting zeroPowerBehavior to BRAKE enables a "brake mode". This causes the motor to
         * slow down much faster when it is coasting. This creates a much more controllable
         * drivetrain. As the robot stops much quicker.
         */
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);

        // Other mechanisms
        intake.setZeroPowerBehavior(BRAKE);
        intake.setDirection(DcMotor.Direction.FORWARD);
        indexer.setZeroPowerBehavior(BRAKE);
        indexer.setDirection(DcMotor.Direction.FORWARD);

        topShooter.setZeroPowerBehavior(FLOAT);
        topShooter.setDirection(DcMotor.Direction.FORWARD);
        topShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        topShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(TOP_SHOOTER_P, TOP_SHOOTER_I, TOP_SHOOTER_D, TOP_SHOOTER_F));
        bottomShooter.setZeroPowerBehavior(FLOAT);
        bottomShooter.setDirection(DcMotor.Direction.FORWARD);
        bottomShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bottomShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(BOTTOM_SHOOTER_P, BOTTOM_SHOOTER_I, BOTTOM_SHOOTER_D, BOTTOM_SHOOTER_F));


        /*
         * set Plow servos to an initial value to initialize the servo controller
         */
        leftPlowServo.setPower(0);
        rightPlowServo.setPower(0);

        // Plow Servo Directions: Positive Power is Deploy, Negative is Stow
        leftPlowServo.setDirection(CRServo.Direction.FORWARD);
        rightPlowServo.setDirection(CRServo.Direction.REVERSE);

        // Retrieve the IMU from the hardware map
        imu = hwMap.get(IMU.class, "imu");
        // Orientation parameters should match Control Hub on robot
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT));
        // Without this, the REV Hub's orientation is assumed to be logo up / USB forward
        imu.initialize(parameters);
    }

    /**
     * Runs intake based on state
     */
    public void runIntake() {
        // Set Power
        switch (currentIntakeState) {
            case INTAKING:
                intake.setPower(INTAKE_POWER);
                break;
            case OUTTAKING:
                intake.setPower(OUTTAKE_POWER);
                break;
            case STOP:
                intake.setPower(0);
                break;
        }
    }

    /**
     * Runs indexer based on state
     */
    public void runIndexer() {
        // Set Power
        switch (currentIndexerState) {
            case FEED:
                indexer.setPower(INDEXER_FEED_POWER);
                break;
            case FEED_SLOW:
                indexer.setPower(INDEXER_FEED_SLOW_POWER);
                break;
            case REVERSE:
                indexer.setPower(INDEXER_REVERSE_POWER);
                break;
            case STOP:
                indexer.setPower(0);
                break;
        }
    }

    /**
     * Runs shooter based on state
     * TODO: Use a PID loop and store target RPM as constant
     */
    public void runShooter() {
        // Set Power
        switch (currentShooterState) {
            case SHOOTING:
                topShooter.setVelocity(TOP_SHOOTER_TARGET_VELOCITY);
                bottomShooter.setVelocity(BOTTOM_SHOOTER_TARGET_VELOCITY);
                break;
            case REVERSE:
                topShooter.setPower(-1);
                bottomShooter.setPower(-1);
                break;
            case STOP:
                topShooter.setPower(0);
                bottomShooter.setPower(0);
                break;
        }
    }

    /**
     * Runs plow based on state
     */
    public void runPlow() {
        // Set Power
        switch (currentPlowState) {
            case DEPLOYING:
                leftPlowServo.setPower(PLOW_DEPLOYING_POWER);
                rightPlowServo.setPower(PLOW_DEPLOYING_POWER);
                break;
            case DEPLOY_HOLD:
                leftPlowServo.setPower(PLOW_DEPLOY_HOLD_POWER);
                rightPlowServo.setPower(PLOW_DEPLOY_HOLD_POWER);
                break;
            case STOWING:
                leftPlowServo.setPower(PLOW_STOWING_POWER);
                rightPlowServo.setPower(PLOW_STOWING_POWER);
                break;
            case STOW_HOLD:
                leftPlowServo.setPower(PLOW_STOW_HOLD_POWER);
                rightPlowServo.setPower(PLOW_STOW_HOLD_POWER);
                break;
        }
    }

    /**
     * Handles all Field Centric Drive using IMU getYaw().
     * Rotates joystick vector (x, y) by robot heading and passes it on to robotCentricDrive().
     * Therefore,this method depends on robotCentricDrive()
     * @param x left joystick x to control translation
     * @param y left joystick y to control translation
     * @param rx right joystick x to control rotation
     */
    public void fieldCentricDrive(double x, double y, double rx) {
        // Negate y because positive should go forwards away from driver
        y = -y;
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        // We rotate the left joystick vector <x, y> by botHeading
        // Then we pass in this new rotated vector to robotCentricDrive,
        // since the vector now points in the direction from the robot's point of view.
        double rotX = x * Math.cos(botHeading) - y * Math.sin(botHeading);
        double rotY = x * Math.sin(botHeading) + y * Math.cos(botHeading);

        rotX = rotX * 1.1;  // Counteract imperfect strafing

        robotCentricDrive(rotX, rotY, rx);
    }

    /**
     * Handles robot centric drive
     * Currently this method is private because we should only be using robot centric drive
     * @param forward forward power
     * @param strafe strafe (left and right) power
     * @param rotate rotational power
     */
    private void robotCentricDrive(double forward, double strafe, double rotate) {
        leftFrontDrivePower = forward + strafe + rotate;
        rightFrontDrivePower = forward - strafe - rotate;
        leftBackDrivePower = forward - strafe + rotate;
        rightBackDrivePower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontDrivePower), Math.abs(rightFrontDrivePower));
        max = Math.max(max, Math.abs(leftBackDrivePower));
        max = Math.max(max, Math.abs(rightBackDrivePower));

        if (max > 1.0) {
            leftFrontDrivePower /= max;
            rightFrontDrivePower /= max;
            leftBackDrivePower /= max;
            rightBackDrivePower /= max;
        }

        /*
         * Send calculated power to wheels
         */
        leftFrontDrive.setPower(leftFrontDrivePower);
        rightFrontDrive.setPower(rightFrontDrivePower);
        leftBackDrive.setPower(leftBackDrivePower);
        rightBackDrive.setPower(rightBackDrivePower);
    }

    /**
     * Sets the power of all drive motors to 0.
     */
    public void stopDriveMotors() {
        leftFrontDrive.setPower(0);
        rightFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightBackDrive.setPower(0);
    }

    /**
     * Sets the power of motors and mechanisms to 0.
     */
    public void stopAllMotorsAndMechanisms() {
        stopDriveMotors();

        // Other
        intake.setPower(0);
        rightPlowServo.setPower(0);
        leftPlowServo.setPower(0);
    }

    public double getLeftFrontDrivePower() {
        return leftFrontDrivePower;
    }

    public double getRightFrontDrivePower() {
        return rightFrontDrivePower;
    }

    public double getLeftBackDrivePower() {
        return leftBackDrivePower;
    }

    public double getRightBackDrivePower() {
        return rightBackDrivePower;
    }

    public void setCurrentIntakeState(IntakeState state) {
        currentIntakeState = state;
    }

    public IntakeState getCurrentIntakeState() {
        return currentIntakeState;
    }

    public String getCurrentIntakeStateAsString() {
        switch (currentIntakeState) {
            case INTAKING:
                return "INTAKING";
            case OUTTAKING:
                return "OUTTAKING";
            case STOP:
                return "STOP";
            default:
                return "UNKNOWN";
        }
    }

    public void setCurrentIndexerState(IndexerState state) {
        currentIndexerState = state;
    }

    public IndexerState getCurrentIndexerState() {
        return currentIndexerState;
    }

    public String getCurrentIndexerStateAsString() {
        switch (currentIndexerState) {
            case FEED:
                return "FEED";
            case REVERSE:
                return "REVERSE";
            case STOP:
                return "STOP";
            default:
                return "UNKNOWN";
        }
    }

    public void setCurrentShooterState(ShooterState currentShooterState) {
        this.currentShooterState = currentShooterState;
    }

    public ShooterState getCurrentShooterState() {
        return currentShooterState;
    }

    public String getCurrentShooterStateAsString() {
        switch (currentShooterState) {
            case SHOOTING:
                return "SHOOTING";
            case REVERSE:
                return "REVERSE";
            case STOP:
                return "STOP";
            default:
                return "UNKNOWN";
        }
    }

    public double getTopShooterVelocity() {
        return topShooter.getVelocity();
    }

    public boolean topShooterVelocityAboveMin() {
        return (bottomShooter.getVelocity() >= TOP_SHOOTER_MIN_VELOCITY);
    }

    public double getBottomShooterVelocity() {
        return bottomShooter.getVelocity();
    }

    public boolean bottomShooterVelocityAboveMin() {
        return (bottomShooter.getVelocity() >= BOTTOM_SHOOTER_MIN_VELOCITY);
    }

    public void setCurrentPlowState(PlowState state) {
        currentPlowState = state;
    }

    public PlowState getCurrentPlowState() {
        return currentPlowState;
    }

    public String getCurrentPlowStateAsString() {
        switch (currentPlowState) {
            case DEPLOYING:
                return "DEPLOYING";
            case DEPLOY_HOLD:
                return "DEPLOY_HOLD";
            case STOWING:
                return "STOWING";
            case STOW_HOLD:
                return "STOW_HOLD";
            case STOP:
                return "STOP";
            default:
                return "UNKNOWN";
        }
    }

    public double getIMUYawRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public void resetIMUYaw() {
        imu.resetYaw();
    }

    // Motor Currents
    public double getTopShooterCurrent() {
        return topShooter.getCurrent(CurrentUnit.AMPS);
    }

    public double getBottomShooterCurrent() {
        return bottomShooter.getCurrent(CurrentUnit.AMPS);
    }
}