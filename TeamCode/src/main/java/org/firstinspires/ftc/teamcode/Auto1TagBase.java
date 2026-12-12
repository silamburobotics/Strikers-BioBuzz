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
import com.qualcomm.robotcore.hardware.VoltageSensor;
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
    public static double TAG_TIMEOUT_SEC = 12.0;
    public static double SPINUP_WAIT_SEC = 2.3;       // now the LONGEST spin-up wait: it ends early when the flywheel is at speed

    // ---- Shooting-consistency control copied from the Warriors repo (Auto1Red). true = use it; false = the normal AutoFlywheel control ----
    public static boolean USE_WARRIORS_FLYWHEEL = true;
    public static double W_KV = 0.00025;              // power per RPM at 12 V (the "base" power)
    public static double W_KS = 0.0;                  // small constant power to overcome friction
    public static double W_KP = 0.001;                // extra power per RPM of error (100 RPM low -> +0.10 power)
    public static double W_KI = 0.0005;               // removes the last bit of steady error
    public static double I_ZONE_RPM = 150.0;          // only build up KI when within this many RPM of target
    public static double READY_TOLERANCE_RPM = 25.0;  // wait-until-at-speed: measured RPM must be within +/- this of target...
    public static double READY_HOLD_MS = 200.0;       // ...continuously for this long
    public static double READY_TIMEOUT_SEC = 1.5;     // longest wait before the second shot (never get stuck)
    public static double SHOOT_WAIT_SEC = 1.5;
    public static double INITIAL_BACK_IN = 1.0;       // move back this far after the flywheel is at speed, before the shot
    public static double OPEN_BACK_IN = 9.0;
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
    public static double FLYWHEEL_RPM = 2350.0;       // fixed flywheel speed for this auto only (not from the battery)
    private double flywheelTargetRPM;
    private double smoothedTargetRPM;
    private VoltageSensor battery;                       // Warriors-style control: battery compensation
    private double wIntegral = 0.0, wVolts = 12.0;
    private final ElapsedTime wLoopTimer = new ElapsedTime();
    private final ElapsedTime wVoltTimer = new ElapsedTime();
    private boolean searchingTag;
    private boolean tagFound;
    private LimelightShooterSubsystem vision;

    protected abstract boolean isRedAlliance();

    @Override
    public void runOpMode() {
        StrikersConfig.applyTelemetrySettings(telemetry);
        flywheelTargetRPM = FLYWHEEL_RPM; // fixed speed for this auto (not from the battery)
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        intake = hardwareMap.get(DcMotorEx.class, StrikersConfig.INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Servo gate = hardwareMap.get(Servo.class, StrikersConfig.GATE_SERVO);
        Servo shifter = hardwareMap.get(Servo.class, StrikersConfig.SHIFTER_SERVO);
        gate.setPosition(StrikersConfig.OPEN_POSITION);
        shifter.setPosition(StrikersConfig.SHIFTER_CLOSED_POSITION);

        Servo intakeLiftRight;
        try {
            AutoLift.setupLeft(hardwareMap); // left lift servo moves together with the right one, like teleop
            intakeLiftRight = hardwareMap.get(Servo.class, StrikersConfig.INTAKE_LIFT_RIGHT_NAME);
            intakeLiftRight.setDirection(Servo.Direction.REVERSE);
        } catch (Exception e) {
            intakeLiftRight = null;
        }
        if (intakeLiftRight != null) {
            AutoLift.set(intakeLiftRight, StrikersConfig.INTAKE_LIFT_UP_POS);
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
        if (USE_WARRIORS_FLYWHEEL) {
            shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Warriors control sets the power itself; the encoder still counts for RPM
            try {
                battery = hardwareMap.voltageSensor.iterator().next();
                double v = battery.getVoltage();
                if (v > 6.0) wVolts = v;
            } catch (Exception e) {
                battery = null; // no battery compensation (treated as 12 V)
            }
        }

        vision = new LimelightShooterSubsystem(hardwareMap);
        telemetry.addData("Status", "Ready - %s Start 1 tag auto", isRedAlliance() ? "RED" : "BLUE");
        telemetry.addData("Flywheel RPM (fixed)", "%.0f", flywheelTargetRPM);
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
        waitForFlywheelReady(rpm, SPINUP_WAIT_SEC, "Spinning up", true);
        moveAlongHeading(drive, -INITIAL_BACK_IN);   // move 1 in back (before the shot)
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
            waitForFlywheelReady(rpm, READY_TIMEOUT_SEC, "Recovering speed", false);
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
            AutoLift.set(lift, StrikersConfig.INTAKE_LIFT_DOWN_POS);
        }
    }

    private void liftUp(Servo lift) {
        if (lift != null && opModeIsActive()) {
            AutoLift.set(lift, StrikersConfig.INTAKE_LIFT_UP_POS);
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

    /**
     * Waits until the flywheel is really at speed (measured RPM within READY_TOLERANCE_RPM of the target for READY_HOLD_MS),
     * or until timeoutSec passes (so the auto never gets stuck). Same idea as the Warriors Auto1Red.
     * If USE_WARRIORS_FLYWHEEL is false: waits the full timeout when holdFullTimeIfDisabled is true, otherwise does not wait.
     */
    private void waitForFlywheelReady(double targetRPM, double timeoutSec, String label, boolean holdFullTimeIfDisabled) {
        if (!USE_WARRIORS_FLYWHEEL) {
            if (holdFullTimeIfDisabled) holdFlywheel(targetRPM, timeoutSec, label);
            return;
        }
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime inBand = new ElapsedTime();
        boolean wasInBand = false;
        while (opModeIsActive() && timer.seconds() < timeoutSec) {
            double rpm1 = updateFlywheel(targetRPM);
            boolean isInBand = smoothedTargetRPM >= targetRPM && Math.abs(targetRPM - rpm1) <= READY_TOLERANCE_RPM;
            if (isInBand && !wasInBand) inBand.reset();
            wasInBand = isInBand;
            if (isInBand && inBand.milliseconds() >= READY_HOLD_MS) break;
            telemetry.addData("Step", label);
            telemetry.addData("Time", "%.1f / %.1f s (max)", timer.seconds(), timeoutSec);
            telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", targetRPM, rpm1);
            telemetry.update();
            sleep(20);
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
        if (!USE_WARRIORS_FLYWHEEL) {
            return AutoFlywheel.update(shooter1, shooter2, smoothedTargetRPM); // normal control
        }

        // Warriors control (copied from the Warriors Auto1Red): ONE power, sent to BOTH motors, battery-compensated:
        //     power = (KS + KV * rpm) * 12 V / battery + KP * error + KI * integral(error)
        double rpm = Math.abs((shooter1.getVelocity() * 60.0) / StrikersConfig.TICKS_PER_REV);
        double dt = Math.min(wLoopTimer.seconds(), 0.1);
        wLoopTimer.reset();
        if (battery != null && wVoltTimer.milliseconds() > 250) {   // battery read is slow: only 4x per second
            try {
                double v = battery.getVoltage();
                if (v > 6.0) wVolts = v;
            } catch (Exception ignored) {
            }
            wVoltTimer.reset();
        }
        double power;
        if (smoothedTargetRPM > 50.0) {
            double error = smoothedTargetRPM - rpm;
            if (Math.abs(error) < I_ZONE_RPM) wIntegral += error * dt;
            if (W_KI > 0) wIntegral = Range.clip(wIntegral, -0.2 / W_KI, 0.2 / W_KI);   // KI part limited to +/-0.2 power
            double feedforward = (W_KS + W_KV * smoothedTargetRPM) * 12.0 / wVolts;
            power = Range.clip(feedforward + W_KP * error + W_KI * wIntegral, 0.0, 1.0);
        } else {
            wIntegral = 0.0;
            power = 0.0;
        }
        shooter1.setPower(power);
        shooter2.setPower(power);
        return rpm;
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
