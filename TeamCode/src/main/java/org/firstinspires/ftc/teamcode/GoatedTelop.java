package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subSystems.Turretss;
import org.firstinspires.ftc.teamcode.utils.CombinedServo;

@Configurable
@TeleOp(name = "Goated Telop", group = ".ftc14212")
public class GoatedTelop extends OpMode {

    private Follower follower;

    // Motors
    private DcMotorEx indexer;
    private DcMotorEx shooterL;
    private DcMotorEx shooterR;
    private DcMotorEx intake;

    // Servos / Subsystems
    private Servo stopper;
    private CombinedServo hood;
    private Servo led;
    private final Turretss turret = new Turretss();
    private DigitalChannel beams;

    // TARGET FIELD COORDINATES
    public static double TARGET_X = 15.0;
    public static double TARGET_Y = 140.0;

    // ROBOT STARTING POSE (Set these to match your actual starting position on the field)
    public static double STARTING_X = 12.0;
    public static double STARTING_Y = 24.0;
    public static double STARTING_HEADING_DEG = 90.0; // Heading in degrees when initialized

    // TURRET TUNING PARAMETERS
    // Set to true if positive motor power turns the turret clockwise
    public static boolean INVERT_TURRET_DIRECTION = false;
    // Set to 180.0 if the shooter physically shoots out the BACK of the robot
    public static double TURRET_OFFSET_DEGREES = 0.0;

    // PRESETS
    public static double STOPPER_CLOSED = 0.5;
    public static double STOPPER_OPENED = 0.0;
    public static int SHOOTING_SECOND_VELOCITY = 2020;
    public static double HOOD_SECOND = 0.28;

    // Positions & States
    private double stopperCpos = 0.5;
    private double hoodCpos = 0.0;
    private double ledCpos = 0.611;
    private double turretTpos = 0.0;
    private int shooterVelo = 0;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);

        // Set the starting pose so follower.getPose() isn't (0,0,0)
        follower.setStartingPose(new Pose(
                STARTING_X,
                STARTING_Y,
                Math.toRadians(STARTING_HEADING_DEG)
        ));

        // Initialize Turret Subsystem
        turret.init(hardwareMap);

        // Hardware maps matching auto
        beams = hardwareMap.get(DigitalChannel.class, "bb");
        shooterL = hardwareMap.get(DcMotorEx.class, "shooterL");
        shooterR = hardwareMap.get(DcMotorEx.class, "shooterR");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        indexer = hardwareMap.get(DcMotorEx.class, "indexer");

        stopper = hardwareMap.get(Servo.class, "stopper");
        Servo hood1 = hardwareMap.get(Servo.class, "hoodL");
        Servo hood2 = hardwareMap.get(Servo.class, "hoodR");
        hood = new CombinedServo(hood1, hood2);
        led = hardwareMap.get(Servo.class, "led");

        // Directions & limits matching auto
        beams.setMode(DigitalChannel.Mode.INPUT);
        shooterR.setDirection(DcMotorEx.Direction.REVERSE);
        indexer.setDirection(DcMotorEx.Direction.REVERSE);

        hood.scaleRange(0, 0.37);
        stopper.scaleRange(0.42, 1);

        // Starting positions
        hood.setPosition(0);
        led.setPosition(0.611);
        stopper.setPosition(stopperCpos = STOPPER_CLOSED);
        turretTpos = 0;

        // Controller LEDs
        gamepad1.setLedColor(0, 255, 255, -1);
        gamepad2.setLedColor(0, 255, 0, -1);

        telemetry.addLine("PHANTOM Team 14212 TeleOp Initialized!");
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        // --- 1. DRIVING CONTROLS ---
        follower.setTeleOpDrive(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );
        follower.update();

        // --- 2. TURRET AUTO-AIMING CALCULATION ---
        Pose currentPose = follower.getPose();
        turretTpos = calculateTurretTargetAngle(currentPose, TARGET_X, TARGET_Y);

        // --- 3. SHOOTER & FEEDING LOGIC ---
        if (gamepad1.left_bumper) {
            // LB: Final Shooting
            shooterVelo = SHOOTING_SECOND_VELOCITY;
            hoodCpos = HOOD_SECOND;
            stopperCpos = STOPPER_OPENED;
            intake.setPower(1.0);
            indexer.setPower(1.0);
        } else if (gamepad1.right_bumper) {
            // RB: Rev Up Flywheels only
            shooterVelo = SHOOTING_SECOND_VELOCITY;
            hoodCpos = HOOD_SECOND;
            stopperCpos = STOPPER_CLOSED;
            indexer.setPower(0);

            handleIntakeTriggers();
        } else {
            // Idle Shooter
            shooterVelo = 0;
            hoodCpos = 0;
            stopperCpos = STOPPER_CLOSED;
            indexer.setPower(0);

            handleIntakeTriggers();
        }

        // --- 4. APPLY HARDWARE COMMANDS ---
        stopper.setPosition(stopperCpos);
        hood.setPosition(hoodCpos);
        led.setPosition(ledCpos);

        turret.setTargetAngle(turretTpos);
        turret.update();

        shooterR.setVelocity(shooterVelo);
        shooterL.setVelocity(shooterVelo);

        // --- 5. TELEMETRY ---
        telemetry.addLine("PHANTOM Team 14212!");
        telemetry.addData("Robot Pose X", currentPose.getX());
        telemetry.addData("Robot Pose Y", currentPose.getY());
        telemetry.addData("Robot Heading (deg)", Math.toDegrees(currentPose.getHeading()));
        telemetry.addData("Calculated Turret Angle", turretTpos);
        telemetry.addData("Shooter Target Velo", shooterVelo);
        telemetry.addData("Shooter Actual Velo", shooterR.getVelocity());
        telemetry.update();
    }

    private void handleIntakeTriggers() {
        if (gamepad1.right_trigger > 0.1) {
            intake.setPower(gamepad1.right_trigger);
        } else if (gamepad1.left_trigger > 0.1) {
            intake.setPower(-gamepad1.left_trigger);
        } else {
            intake.setPower(0);
        }
    }

    /**
     * Calculates the required turret angle (in degrees) relative to the robot's current heading.
     */
    private double calculateTurretTargetAngle(Pose robotPose, double targetX, double targetY) {
        double dx = targetX - robotPose.getX();
        double dy = targetY - robotPose.getY();

        // Field angle toward target (in radians)
        double globalTargetAngle = Math.atan2(dy, dx);

        // Relative angle from robot's heading vector
        double relativeAngle = globalTargetAngle - robotPose.getHeading();

        // Safe normalization to [-PI, PI]
        relativeAngle = AngleUnit.normalizeRadians(relativeAngle);

        // Convert to degrees
        double targetDegrees = Math.toDegrees(relativeAngle);

        if (INVERT_TURRET_DIRECTION) {
            targetDegrees = -targetDegrees;
        }

        return targetDegrees + TURRET_OFFSET_DEGREES;
    }
}