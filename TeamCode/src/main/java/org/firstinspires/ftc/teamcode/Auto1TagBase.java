package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Shared Start 1 auto: follows the 1Red/1Blue route only after detecting an AprilTag
 * for the active alliance. If no tag is detected, runs the configured park-only route.
 */
@Config
public abstract class Auto1TagBase extends LinearOpMode {

    public static double AUTO_PERIOD_SEC = 30.0;
    public static double MIN_REMAINING_TIME_FOR_TAG_ROUTE_SEC = 10.0;
    public static double TAG_TIMEOUT_SEC = 21.0;
    public static double SPINUP_WAIT_SEC = 2.3;
    public static double SHOOT_WAIT_SEC = 1.2;
    public static double OPEN_BACK_IN = 10.0;
    public static double OPEN_SHIFT_RIGHT_IN = 50.0;
    public static double OPEN_FORWARD_IN = 8.0;
    public static double OPEN_WAIT_SEC = 1.0;
    public static double OPEN_SHIFT_LEFT_IN = 48.0;

    public static double F_GATE_WAIT_SEC = 1.0;
    public static double F_SHIFT_RIGHT_1_IN = 34.0;
    public static double F_BACK_1_IN = 32.0;
    public static double F_TURN_1_DEG = -90.0;
    public static double F_FORWARD_1_IN = 12.0;
    public static double F_WAIT_1_SEC = 2.0;
    public static double F_BACK_2_IN = 12.0;
    public static double F_SHIFT_RIGHT_2_IN = 48.0;
    public static double F_FORWARD_2_IN = 18.0;

    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private DcMotorEx intake;
    private double flywheelTargetRPM;
    private double smoothedTargetRPM;
    private boolean searchingTag;
    private boolean tagFound;
    private LimelightShooterSubsystem vision;

    protected abstract boolean isRedAlliance();

    @Override
    public void runOpMode() {
        flywheelTargetRPM = StrikersConfig.getBatteryAdjustedRPM(hardwareMap);
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        intake = hardwareMap.get(DcMotorEx.class, StrikersConfig.INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Servo gate = hardwareMap.get(Servo.class, StrikersConfig.GATE_SERVO);
        Servo shifter = hardwareMap.get(Servo.class, StrikersConfig.SHIFTER_SERVO);
        gate.setPosition(StrikersConfig.OPEN_POSITION);
        shifter.setPosition(StrikersConfig.SHIFTER_CLOSED_POSITION);

        Servo intakeLiftRight;
        try {
            intakeLiftRight = hardwareMap.get(Servo.class, StrikersConfig.INTAKE_LIFT_RIGHT_NAME);
            intakeLiftRight.setDirection(Servo.Direction.REVERSE);
        } catch (Exception e) {
            intakeLiftRight = null;
        }
        if (intakeLiftRight != null) {
            intakeLiftRight.setPosition(StrikersConfig.INTAKE_LIFT_UP_POS);
        }

        shooter1 = hardwareMap.get(DcMotorEx.class, StrikersConfig.MOTOR_1_NAME);
        shooter2 = hardwareMap.get(DcMotorEx.class, StrikersConfig.MOTOR_2_NAME);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(StrikersConfig.MOTOR_2_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        AutoFlywheel.setup(shooter1, shooter2);

        vision = new LimelightShooterSubsystem(hardwareMap);
        telemetry.addData("Status", "Ready - %s Start 1 tag auto", isRedAlliance() ? "RED" : "BLUE");
        telemetry.addData("Flywheel RPM (battery)", "%.0f", flywheelTargetRPM);
        telemetry.addData("Tag search", "Alliance AprilTags only");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            vision.stop();
            return;
        }

        ElapsedTime autoTimer = new ElapsedTime();
        double rpm = flywheelTargetRPM;

        // Keep the 1Red/1Blue opening sequence unchanged.
        updateFlywheel(rpm);
        holdFlywheel(rpm, SPINUP_WAIT_SEC, "Spinning up");
        intake.setPower(StrikersConfig.INTAKE_POWER);
        holdFlywheel(rpm, SHOOT_WAIT_SEC, "Shooting (gate already open)");
        gate.setPosition(StrikersConfig.CLOSED_POSITION);
        moveAlongHeading(drive, -OPEN_BACK_IN);
        shiftSideways(drive, -OPEN_SHIFT_RIGHT_IN);
        liftDown(intakeLiftRight);
        moveAlongHeading(drive, OPEN_FORWARD_IN);
        holdFlywheel(rpm, OPEN_WAIT_SEC, "Waiting");
        liftUp(intakeLiftRight);
        intake.setPower(0.0);

        ElapsedTime tagTimer = new ElapsedTime();
        searchingTag = true;
        shiftSideways(drive, OPEN_SHIFT_LEFT_IN);
      

        while (opModeIsActive() && !tagFound && tagTimer.seconds() < TAG_TIMEOUT_SEC) {
            updateFlywheel(rpm);
            telemetry.addData("AprilTag", tagFound ? "DETECTED" : "NOT DETECTED - looking");
            telemetry.addData("Time", "%.1f / %.1f s", tagTimer.seconds(), TAG_TIMEOUT_SEC);
            telemetry.addData("Tags seen", vision.getTagsSeenSummary());
            telemetry.update();
            if (!tagFound) {
                sleep(20);
            }
        }
        searchingTag = false;
        if (!opModeIsActive()) {
            vision.stop();
            return;
        }
        if (tagFound) {
            // Same second-gate and movement sequence as 1Red/1Blue.
            intake.setPower(StrikersConfig.INTAKE_POWER);
            gate.setPosition(StrikersConfig.OPEN_POSITION);
            holdFlywheel(rpm, F_GATE_WAIT_SEC, "Tag found: gate open");
            intake.setPower(0.0);
            gate.setPosition(StrikersConfig.CLOSED_POSITION);

            double remainingAutoTime = AUTO_PERIOD_SEC - autoTimer.seconds();
            if (remainingAutoTime > MIN_REMAINING_TIME_FOR_TAG_ROUTE_SEC) {
                shiftSideways(drive, -F_SHIFT_RIGHT_1_IN);
                moveAlongHeading(drive, -F_BACK_1_IN);
                intake.setPower(StrikersConfig.INTAKE_POWER);
                turnDegrees(drive, F_TURN_1_DEG);
                liftDown(intakeLiftRight);
                moveAlongHeading(drive, F_FORWARD_1_IN);
                holdFlywheel(rpm, F_WAIT_1_SEC, "Waiting");
                moveAlongHeading(drive, -F_BACK_2_IN);
                liftUp(intakeLiftRight);
                shiftSideways(drive, -F_SHIFT_RIGHT_2_IN);
                moveAlongHeading(drive, F_FORWARD_2_IN);

                while (opModeIsActive()) {
                    double measuredRPM = updateFlywheel(rpm);
                    telemetry.addData("Status", "Tag found - done, intake and flywheel running");
                    telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", rpm, measuredRPM);
                    telemetry.update();
                    sleep(20);
                }
            } else {
                runParkingRoute(drive, gate);
            }
        } else {
            runParkingRoute(drive, gate);
        }
        vision.stop();
    }

    private void runParkingRoute(MecanumDrive drive, Servo gate) {
        gate.setPosition(StrikersConfig.CLOSED_POSITION);
        shiftSideways(drive, -F_SHIFT_RIGHT_1_IN);
        moveAlongHeading(drive, -(F_BACK_1_IN + F_SHIFT_RIGHT_2_IN));
        shiftSideways(drive, -F_FORWARD_2_IN);
        stopEverything(drive, gate);
    }

    private void liftDown(Servo lift) {
        if (lift != null && opModeIsActive()) {
            lift.setPosition(StrikersConfig.INTAKE_LIFT_DOWN_POS);
        }
    }

    private void liftUp(Servo lift) {
        if (lift != null && opModeIsActive()) {
            lift.setPosition(StrikersConfig.INTAKE_LIFT_UP_POS);
        }
    }

    private void moveAlongHeading(MecanumDrive drive, double inches) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        runWithFlywheel(drive.actionBuilder(here)
                .strafeTo(new Vector2d(
                        here.position.x + inches * Math.cos(heading),
                        here.position.y + inches * Math.sin(heading)))
                .build());
    }

    private void shiftSideways(MecanumDrive drive, double leftInches) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        runWithFlywheel(drive.actionBuilder(here)
                .strafeTo(new Vector2d(
                        here.position.x - leftInches * Math.sin(heading),
                        here.position.y + leftInches * Math.cos(heading)))
                .build());
    }

    private void turnDegrees(MecanumDrive drive, double degrees) {
        if (!opModeIsActive()) return;
        runWithFlywheel(drive.actionBuilder(drive.localizer.getPose())
                .turn(Math.toRadians(degrees))
                .build());
    }

    private void runWithFlywheel(Action action) {
        boolean running = true;
        while (opModeIsActive() && running) {
            updateFlywheel(flywheelTargetRPM);
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);
            if (StrikersConfig.DASHBOARD_ENABLED) {
                FtcDashboard.getInstance().sendTelemetryPacket(packet);
            }
        }
    }

    private void holdFlywheel(double targetRPM, double seconds, String label) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            double measuredRPM = updateFlywheel(targetRPM);
            telemetry.addData("Step", label);
            telemetry.addData("Time", "%.1f / %.1f s", timer.seconds(), seconds);
            telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", targetRPM, measuredRPM);
            telemetry.update();
            sleep(20);
        }
    }

    private double updateFlywheel(double targetRPM) {
        vision.update(isRedAlliance());
        if (searchingTag && vision.isTargetVisible()) {
            tagFound = true;
        }

        double maxRPMChangePerLoop = 60.0;
        smoothedTargetRPM += Range.clip(targetRPM - smoothedTargetRPM,
                -maxRPMChangePerLoop, maxRPMChangePerLoop);
        return AutoFlywheel.update(shooter1, shooter2, smoothedTargetRPM);
    }

    private void stopEverything(MecanumDrive drive, Servo gate) {
        shooter1.setPower(0.0);
        shooter2.setPower(0.0);
        intake.setPower(0.0);
        gate.setPosition(StrikersConfig.CLOSED_POSITION);
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        telemetry.addData("Status", "Parked, everything stopped");
        telemetry.update();
    }
}
