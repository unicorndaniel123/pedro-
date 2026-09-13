package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@TeleOp(name = "Ri30hr", group = ".ftc14212")
public class Ri30hr_BIOBUZZ extends OpMode {


    private Follower follower;

    // Motors
    private DcMotorEx indexer;
    private DcMotorEx shooterL;
    private DcMotorEx shooterR;
    private DcMotorEx intake;

    // Other hardware
    private Servo led;
    private DigitalChannel beams;

    // ROBOT STARTING POSE
    public static double STARTING_X = 12.0;
    public static double STARTING_Y = 24.0;
    public static double STARTING_HEADING_DEG = 90.0;

    // SHOOTER VELOCITY SETTINGS
    public static int SHOOTER_VELOCITY = 2020;
    public static int DPAD_VELOCITY_STEP = 50;

    // Prevent holding the D-pad from changing velocity too quickly
    private boolean dpadUpPressed = false;
    private boolean dpadDownPressed = false;

    // States
    private double ledCpos = 0.611;

    @Override
    public void init() {

        // Pedro Pathing is ONLY being used for driving
        follower = Constants.createFollower(hardwareMap);

        // Set the starting pose
        follower.setStartingPose(new Pose(
                STARTING_X,
                STARTING_Y,
                Math.toRadians(STARTING_HEADING_DEG)
        ));

        // Hardware maps
        beams = hardwareMap.get(DigitalChannel.class, "bb");

        shooterL = hardwareMap.get(DcMotorEx.class, "shooterL");
        shooterR = hardwareMap.get(DcMotorEx.class, "shooterR");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        indexer = hardwareMap.get(DcMotorEx.class, "indexer");

        led = hardwareMap.get(Servo.class, "led");

        // Directions
        beams.setMode(DigitalChannel.Mode.INPUT);

        shooterR.setDirection(DcMotorEx.Direction.REVERSE);
        indexer.setDirection(DcMotorEx.Direction.REVERSE);

        // LED starting position
        led.setPosition(ledCpos);

        // Controller LEDs
        gamepad1.setLedColor(0, 255, 255, -1);
        gamepad2.setLedColor(0, 255, 0, -1);

        telemetry.addLine("PHANTOM Team 14212 TeleOp Initialized!");
        telemetry.addData("Starting Shooter Velocity", SHOOTER_VELOCITY);
        telemetry.addLine("Turret Disabled");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {

        // =========================================================
        // 1. DRIVING CONTROLS
        // =========================================================

        follower.setTeleOpDrive(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        follower.update();


        // =========================================================
        // 2. GET CURRENT ROBOT POSE
        // Only used for telemetry now
        // =========================================================

        Pose currentPose = follower.getPose();


        // =========================================================
        // 3. MANUAL SHOOTER VELOCITY CONTROL
        //
        // D-PAD UP = Increase velocity
        // D-PAD DOWN = Decrease velocity
        // =========================================================

        if (gamepad1.dpad_up && !dpadUpPressed) {
            SHOOTER_VELOCITY += DPAD_VELOCITY_STEP;
        }

        if (gamepad1.dpad_down && !dpadDownPressed) {

            SHOOTER_VELOCITY -= DPAD_VELOCITY_STEP;

            // Prevent negative velocity
            if (SHOOTER_VELOCITY < 0) {
                SHOOTER_VELOCITY = 0;
            }
        }

        // Remember D-pad states
        dpadUpPressed = gamepad1.dpad_up;
        dpadDownPressed = gamepad1.dpad_down;


        // =========================================================
        // 4. SHOOTER & FEEDING LOGIC
        // =========================================================

        if (gamepad1.left_bumper) {

            // LB = Shoot and feed
            shooterL.setVelocity(SHOOTER_VELOCITY);
            shooterR.setVelocity(SHOOTER_VELOCITY);

            intake.setPower(1.0);
            indexer.setPower(1.0);

        } else if (gamepad1.right_bumper) {

            // RB = Spin up shooter only
            shooterL.setVelocity(SHOOTER_VELOCITY);
            shooterR.setVelocity(SHOOTER_VELOCITY);

            indexer.setPower(0);

            handleIntakeTriggers();

        } else {

            // Shooter off
            shooterL.setVelocity(0);
            shooterR.setVelocity(0);

            indexer.setPower(0);

            handleIntakeTriggers();
        }


        // =========================================================
        // 5. OTHER HARDWARE
        // =========================================================

        led.setPosition(ledCpos);


        // =========================================================
        // 6. TELEMETRY
        // =========================================================

        telemetry.addLine("PHANTOM Team 14212!");

        telemetry.addData("Robot Pose X", currentPose.getX());
        telemetry.addData("Robot Pose Y", currentPose.getY());

        telemetry.addData(
                "Robot Heading (deg)",
                Math.toDegrees(currentPose.getHeading())
        );

        telemetry.addData("Turret", "DISABLED");

        telemetry.addData(
                "Shooter Selected Velocity",
                SHOOTER_VELOCITY
        );

        telemetry.addData(
                "Shooter Actual Velocity",
                shooterR.getVelocity()
        );

        telemetry.addData(
                "Velocity Step",
                DPAD_VELOCITY_STEP
        );

        telemetry.update();
    }


// =============================================================
// INTAKE CONTROLS
// =============================================================

    private void handleIntakeTriggers() {

        if (gamepad1.right_trigger > 0.1) {

            intake.setPower(gamepad1.right_trigger);

        } else if (gamepad1.left_trigger > 0.1) {

            intake.setPower(-gamepad1.left_trigger);

        } else {

            intake.setPower(0);
        }
    }


}
