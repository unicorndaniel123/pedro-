package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subSystems.Turretss;
import org.firstinspires.ftc.teamcode.utils.CombinedServo;

@Configurable
@Autonomous(name = "blue_auto", group = ".ftc14212")
public class blue_auto extends OpMode {
    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private ElapsedTime timer;
    // motors
    DcMotorEx indexer; // 1260 rpm
    DcMotorEx shooterL; // 6000 rpm
    DcMotorEx shooterR; // 6000 rpm
    DcMotorEx intake; // 1150 rpm
    // servos / subsystems
    Servo stopper; // 1x axon max
    CombinedServo hood; // 2x axon mini
    Servo led; // 2x gobilda led lights RGB

    // Turret Subsystem reference
    private final Turretss turret = new Turretss();

    // positions
    double stopperCpos = 0.45;
    double hoodCpos = 0;
    double ledCpos = 0.611;
    double turretTpos = 0; // Tracks target turret angle in degrees
    int shooterVelo = 0;
    boolean timerReset = false;

    // PRESETS
    double STOPPER_CLOSED = 0.5;
    int STOPPER_OPENED = 0;
    int SHOOTING_FIRST_ANGLE = 5;
    int SHOOTING_SECOND_ANGLE = 15;
    int SHOOTING_FIRST_VELOCITY = 1850;
    int SHOOTING_SECOND_VELOCITY = 2030;
    double HOOD_FIRST = 0;
    double HOOD_SECOND = 0.28;
    DigitalChannel beams;
    private int pathState;
    public static final Pose startPose = new Pose(18.8, 121.6, Math.toRadians(140));
    public static final Pose shoot1Pose = new Pose(59, 88.7, Math.toRadians(140));
    public static final Pose intakeClosePose = new Pose(18, 87, Math.toRadians(180));
    public static final Pose shooting2Pose = new Pose(68, 79, Math.toRadians(140));
    public static final Pose intakeMidPose = new Pose(9.5, 61, Math.toRadians(180));
    public static final Pose intakeMidControlPose = new Pose(50.6, 54.6);
    public static final Pose shoot3Pose = new Pose(68, 79, Math.toRadians(140));
    public static final Pose shoot3ControlPose = new Pose(46.3, 62.4);

    public static final Pose lastIntakePose = new Pose(10.3, 37, Math.toRadians(180));
    public static final Pose lastIntakeControlPose = new Pose(71.8, 26.4);

    public static final Pose shoot4Pose = new Pose(68, 79, Math.toRadians(140));
    public static final Pose finalPose = new Pose(22.5, 70, Math.toRadians(90));

    private PathChain shoot1,
            intakeClose,
            shooting2,
            intakeMid,
            shoot3,
            lastIntake,
            shoot4,
            park;

    /* preload lines */
    boolean shoot1Started = false;
    boolean intakeeCloseStarted = false;
    boolean shooting2Started = false;
    boolean intakeMidStarted = false;

    boolean shoot3Started = false;
    boolean lastIntakeStarted = false;
    boolean shoot4Started = false;
    boolean parkStarted = false;

    public void buildPaths() {
        shoot1 = follower.pathBuilder()
                .addPath(new BezierLine(
                        startPose,
                        shoot1Pose
                ))
                .setConstantHeadingInterpolation(shoot1Pose.getHeading())
                .build();

        intakeClose = follower.pathBuilder()
                .addPath(new BezierLine(
                        shoot1Pose,
                        intakeClosePose
                ))
                .setConstantHeadingInterpolation(intakeClosePose.getHeading())
                .build();

        shooting2 = follower.pathBuilder()
                .addPath(new BezierLine(
                        intakeClosePose,
                        shooting2Pose
                ))
                .setConstantHeadingInterpolation(shooting2Pose.getHeading())
                .build();

        intakeMid = follower.pathBuilder()
                .addPath(new BezierCurve(
                        shooting2Pose,
                        intakeMidControlPose,
                        intakeMidPose
                ))
                .setConstantHeadingInterpolation(intakeMidPose.getHeading())
                .build();

        shoot3 = follower.pathBuilder()
                .addPath(new BezierCurve(
                        intakeMidPose,
                        shoot3ControlPose,
                        shoot3Pose
                ))
                .setConstantHeadingInterpolation(shoot3Pose.getHeading())
                .build();

        lastIntake = follower.pathBuilder()
                .addPath(new BezierCurve(
                        shoot3Pose,
                        lastIntakeControlPose,
                        lastIntakePose
                ))
                .setConstantHeadingInterpolation(lastIntakePose.getHeading())
                .build();

        shoot4 = follower.pathBuilder()
                .addPath(new BezierLine(
                        lastIntakePose,
                        shoot4Pose
                ))
                .setConstantHeadingInterpolation(shoot4Pose.getHeading())
                .build();

        park = follower.pathBuilder()
                .addPath(new BezierLine(
                        shoot4Pose,
                        finalPose
                ))
                .setConstantHeadingInterpolation(finalPose.getHeading())
                .build();
    }

    /**
     * This method is called once at the init of the OpMode.
     **/
    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        actionTimer = new Timer();
        timer = new ElapsedTime();
        opmodeTimer.resetTimer();
        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);

        // Initialize Turret Subsystem
        turret.init(hardwareMap);

        beams = hardwareMap.get(DigitalChannel.class, "bb");
        // motors
        shooterL = hardwareMap.get(DcMotorEx.class, "shooterL"); // 6000 rpm
        shooterR = hardwareMap.get(DcMotorEx.class, "shooterR"); // 6000 rpm
        intake = hardwareMap.get(DcMotorEx.class, "intake"); // 1150 rpm
        indexer = hardwareMap.get(DcMotorEx.class, "indexer"); // 1150 rpm
        // servos
        stopper = hardwareMap.get(Servo.class, "stopper"); // 1x axon max
        Servo hood1 = hardwareMap.get(Servo.class, "hoodL");
        Servo hood2 = hardwareMap.get(Servo.class, "hoodR");
        hood = new CombinedServo(hood1, hood2); // 1x axon mini
        led = (hardwareMap.get(Servo.class, "led")); // 2x gobilda led lights RGB

        // directions
        beams.setMode(DigitalChannel.Mode.INPUT);
        shooterR.setDirection(DcMotorEx.Direction.REVERSE);
        indexer.setDirection(DcMotorEx.Direction.REVERSE);
        // limits
        hood.scaleRange(0, 0.37);
        stopper.scaleRange(0.42, 1);
        // starting pos
        hood.setPosition(0);
        led.setPosition(0.611);
        stopper.setPosition(stopperCpos = 0.5);
        turretTpos = 0; // Default center

        // colors
        gamepad1.setLedColor(0, 255, 255, -1);
        gamepad2.setLedColor(0, 255, 0, -1);
        // telemetry
        telemetry.addLine("PHANTOM Team 14212!");
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 1: // First Shooting Position
                if (!shoot1Started) {
                    follower.setMaxPower(0.8);
                    shooterVelo = SHOOTING_FIRST_VELOCITY;
                    hoodCpos = HOOD_FIRST;
                    stopperCpos = STOPPER_CLOSED;
                    turretTpos = 8; // Set turret angle to 10 degrees for first shoot
                    follower.followPath(shoot1, true);
                    shoot1Started = true;
                }
                if (!follower.isBusy() && shoot1Started) {
                    intake.setPower(1);
                    indexer.setPower(1);
                    stopperCpos = STOPPER_OPENED;
                    if (!timerReset) {
                        timer.reset();
                        timerReset = true;
                    }
                    if (timer.milliseconds() >= 2000) {
                        timerReset = false;
                        follower.setMaxPower(1);
                        setPathState(2);
                    }
                }
                break;

            case 2: // First Intake Path
                if (!intakeeCloseStarted) {
                    shooterVelo = 0;
                    hoodCpos = 0;
                    stopperCpos = STOPPER_CLOSED;
                    intake.setPower(1); // Turn intake on while driving
                    follower.followPath(intakeClose, true);
                    intakeeCloseStarted = true;
                }
                if (!follower.isBusy() && intakeeCloseStarted) {
                    // Dwell 300 ms at intake location to pull in balls
                    if (!timerReset) {
                        timer.reset();
                        timerReset = true;
                    }
                    if (timer.milliseconds() >= 300) {
                        timerReset = false;
                        intake.setPower(0);
                        indexer.setPower(0);
                        setPathState(3);
                    }
                }
                break;

            case 3: // Second Shooting Position
                if (!shooting2Started) {
                    follower.setMaxPower(0.8);
                    shooterVelo = SHOOTING_SECOND_VELOCITY;
                    hoodCpos = HOOD_SECOND;
                    stopperCpos = STOPPER_CLOSED;
                    turretTpos = -6;
                    follower.followPath(shooting2, true);
                    shooting2Started = true;
                }
                if (!follower.isBusy() && shooting2Started) {
                    intake.setPower(1);
                    indexer.setPower(1);
                    stopperCpos = STOPPER_OPENED;
                    if (!timerReset) {
                        timer.reset();
                        timerReset = true;
                    }
                    if (timer.milliseconds() >= 2000) {
                        timerReset = false;
                        follower.setMaxPower(1);
                        setPathState(4);
                    }
                }
                break;

            case 4: // Second Intake Path
                if (!intakeMidStarted) {
                    shooterVelo = 0;
                    hoodCpos = 0;
                    stopperCpos = STOPPER_CLOSED;
                    intake.setPower(1); // Turn intake on while driving
                    follower.followPath(intakeMid, true);
                    intakeMidStarted = true;
                }
                if (!follower.isBusy() && intakeMidStarted) {
                    // Dwell 300 ms at intake location to pull in balls
                    if (!timerReset) {
                        timer.reset();
                        timerReset = true;
                    }
                    if (timer.milliseconds() >= 300) {
                        timerReset = false;
                        intake.setPower(0);
                        indexer.setPower(0);
                        setPathState(5);
                    }
                }
                break;

            case 5: // Third Shooting Position
                if (!shoot3Started) {
                    follower.setMaxPower(0.8);
                    shooterVelo = SHOOTING_SECOND_VELOCITY;
                    hoodCpos = HOOD_SECOND;
                    stopperCpos = STOPPER_CLOSED;
                    turretTpos = -6;
                    follower.followPath(shoot3, true);
                    shoot3Started = true;
                }
                if (!follower.isBusy() && shoot3Started) {
                    intake.setPower(1);
                    indexer.setPower(1);
                    stopperCpos = STOPPER_OPENED;
                    if (!timerReset) {
                        timer.reset();
                        timerReset = true;
                    }
                    if (timer.milliseconds() >= 2000) {
                        timerReset = false;
                        follower.setMaxPower(1);
                        setPathState(6);
                    }
                }
                break;

            case 6: // Third/Last Intake Path
                if (!lastIntakeStarted) {
                    shooterVelo = 0;
                    hoodCpos = 0;
                    stopperCpos = STOPPER_CLOSED;
                    intake.setPower(1); // Turn intake on while driving
                    follower.followPath(lastIntake, true);
                    lastIntakeStarted = true;
                }
                // Check if path is complete OR timed out at 3 seconds
                if ((!follower.isBusy() || pathTimer.getElapsedTimeSeconds() >= 3.0) && lastIntakeStarted) {
                    // Dwell 300 ms at intake location to pull in balls
                    if (!timerReset) {
                        timer.reset();
                        timerReset = true;
                    }
                    if (timer.milliseconds() >= 300) {
                        timerReset = false;
                        intake.setPower(0);
                        indexer.setPower(0);
                        setPathState(7);
                    }
                }
                break;

            case 7: // Fourth Shooting Position
                if (!shoot4Started) {
                    follower.setMaxPower(0.8);
                    shooterVelo = SHOOTING_SECOND_VELOCITY;
                    hoodCpos = HOOD_SECOND;
                    stopperCpos = STOPPER_CLOSED;
                    turretTpos = -6;
                    follower.followPath(shoot4, true);
                    shoot4Started = true;
                }
                if (!follower.isBusy() && shoot4Started) {
                    intake.setPower(1);
                    indexer.setPower(1);
                    stopperCpos = STOPPER_OPENED;
                    if (!timerReset) {
                        timer.reset();
                        timerReset = true;
                    }
                    if (timer.milliseconds() >= 2000) {
                        timerReset = false;
                        follower.setMaxPower(1);
                        setPathState(8);
                    }
                }
                break;

            case 8: // Park
                if (!parkStarted) {
                    intake.setPower(0);
                    indexer.setPower(0);
                    shooterVelo = 0;
                    hoodCpos = 0;
                    stopperCpos = STOPPER_CLOSED;
                    turretTpos = 0; // Return turret to center upon park
                    follower.followPath(park, true);
                    parkStarted = true;
                }
                if (!follower.isBusy() && parkStarted) {
                    setPathState(-1);
                }
                break;
        }
    }

    public void INTAKE() {}
    public void OUTTAKE() {}
    public void RESET_INTAKE() {}
    public void FEED() {}
    public void RESET_SHOOTER_TURRET() {}

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    @Override
    public void loop() {
        follower.update();
        follower.setMaxPower(1);
        autonomousPathUpdate();

        // Update servos and subsystems
        stopper.setPosition(stopperCpos);
        hood.setPosition(hoodCpos);
        led.setPosition(ledCpos);
        turret.setTargetAngle(turretTpos); // Update turret position continuous target

        // shooter code
        shooterR.setVelocity(shooterVelo); // leader
        shooterL.setVelocity(shooterVelo); // follower

        // telemetry
        telemetry.addLine("PHANTOM Team 14212!");
        telemetry.addData("stopper", stopper.getPosition());
        telemetry.addData("hood", hood.getPosition());
        telemetry.addData("turret target (deg)", turret.getTargetAngle());
        telemetry.addData("indexer", indexer.getPower());
        telemetry.addData("intake", intake.getPower());
        telemetry.addData("shooter", shooterR.getVelocity());
        telemetry.addData("led", led.getPosition());
        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }

    @Override
    public void init_loop() {}

    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(1);
    }

    @Override
    public void stop() {}
}