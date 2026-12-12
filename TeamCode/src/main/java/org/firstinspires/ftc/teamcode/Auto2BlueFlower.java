package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * BLUE alliance, Start 2: look for a BLUE AprilTag, shoot once, then pick up at the flower and park.
 *
 * Flywheel on from the first step (gate already open) while looking for a BLUE AprilTag (up to 10 s) -> back 1 -> wait until at speed (max 2)
 *   -> intake on at full power (stays at full power to the end), wait 2 s (shooting; the gate stays OPEN) -> turret 12 deg left -> back 13 -> left 12 -> lift DOWN
 *   -> flywheel -25 RPM -> forward 12 -> wait 2 s -> back 4 -> forward 4 -> wait 3 s -> back 8 -> lift UP -> gate closed -> turret starts back to its start angle -> left 35 -> wait until the turret is back -> stop everything.
 * The turret must be at its CENTER (0 deg) home position when the auto starts.
 */
@Config
@Autonomous(name = "2BlueFlower", group = "Auto")
public class Auto2BlueFlower extends LinearOpMode {

    public static double TAG_TIMEOUT_SEC = 10.0;  // look for a blue AprilTag for up to this long
    public static double FLYWHEEL_RPM = 2350.0;       // fixed flywheel speed for this auto only (not from the battery)
    private double flywheelTargetRPM = FLYWHEEL_RPM;

    // ---- Shooting-consistency control copied from the Warriors repo (Auto1Red). true = use it; false = the normal AutoFlywheel control ----
    public static boolean USE_WARRIORS_FLYWHEEL = true;
    public static double W_KV = 0.00025;              // power per RPM at 12 V (the "base" power)
    public static double W_KS = 0.0;                  // small constant power to overcome friction
    public static double W_KP = 0.001;                // extra power per RPM of error (100 RPM low -> +0.10 power)
    public static double W_KI = 0.0005;               // removes the last bit of steady error
    public static double I_ZONE_RPM = 150.0;          // only build up KI when within this many RPM of target
    public static double READY_TOLERANCE_RPM = 25.0;  // wait-until-at-speed: measured RPM must be within +/- this of target...
    public static double READY_HOLD_MS = 200.0;       // ...continuously for this long
    public static double READY_TIMEOUT_SEC = 2.0;     // longest wait for the flywheel to be at speed before the shot (never get stuck)
    public static double SHOOT_WAIT_SEC = 2.0;    // intake on, gate open: shooting
    public static double SHOOT_INTAKE_POWER = 1.0; // intake power for the shot and for the rest of the auto
    public static double INITIAL_BACK_IN = 1.0;       // first move: back this far after the tag search, before waiting for the flywheel
    public static double EARLY_BACK_IN = 13.0;    // move back after the first shot
    public static double SHIFT_LEFT_IN = 12.0;    // shift left after moving back
    public static double SECOND_MOVE_IN = 12.0;   // forward move after the shift left
    public static double WAIT_BEFORE_BACK_SEC = 2.0;  // wait after the forward move, before moving back
    public static double BACK_IN = 4.0;           // move back after the wait
    public static double FORWARD_2_IN = 4.0;      // forward move after the second back
    public static double WAIT_2_SEC = 3.0;        // wait after that forward move
    public static double BACK_2_IN = 8.0;         // move back after that wait
    public static double FLYWHEEL_RPM_REDUCTION = 25.0; // flywheel RPM lowered by this much after the right lift goes DOWN, for the rest of the auto
    public static double FINAL_SHIFT_LEFT_IN = 35.0; // last sideways shift to the left
    public static double TURRET_LEFT_DEG = 12.0;  // turret MOTOR turns this far LEFT (+ = left) from the 0 deg home after the shot. If it turns the wrong way, make it negative

    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private DcMotorEx turret; // null if the turret is not in the robot configuration
    private int turretTargetTicks = 0;                   // where the turret should be; re-sent to the motor on EVERY loop (like 1RedCamera)
    private boolean turretControl = false;               // true once the turret has been given a target by this auto
    private double smoothedTargetRPM = 0.0;
    private VoltageSensor battery;                       // Warriors-style control: battery compensation
    private double wIntegral = 0.0, wVolts = 12.0;
    private final ElapsedTime wLoopTimer = new ElapsedTime();
    private final ElapsedTime wVoltTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        StrikersConfig.applyTelemetrySettings(telemetry);
        flywheelTargetRPM = FLYWHEEL_RPM; // fixed speed for this auto (not from the battery)
        // Drive (Road Runner + Pinpoint)
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        // Intake
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, StrikersConfig.INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Gate starts OPEN. Shifter starts closed, same as teleop.
        Servo gate = hardwareMap.get(Servo.class, StrikersConfig.GATE_SERVO);
        Servo shifter = hardwareMap.get(Servo.class, StrikersConfig.SHIFTER_SERVO);
        gate.setPosition(StrikersConfig.OPEN_POSITION);
        shifter.setPosition(StrikersConfig.SHIFTER_CLOSED_POSITION);

        // Right intake lift servo, same as teleop: starts UP. (null if it is not in the robot configuration)
        Servo intakeLiftRight;
        try {
            AutoLift.setupLeft(hardwareMap); // left lift servo moves together with the right one, like teleop
            intakeLiftRight = hardwareMap.get(Servo.class, StrikersConfig.INTAKE_LIFT_RIGHT_NAME);
            if (intakeLiftRight != null) {
                intakeLiftRight.setDirection(Servo.Direction.REVERSE);
            }
        } catch (Exception e) {
            intakeLiftRight = null;
        }
        AutoLift.set(intakeLiftRight, StrikersConfig.INTAKE_LIFT_UP_POS);

        // Flywheels
        shooter1 = hardwareMap.get(DcMotorEx.class, StrikersConfig.MOTOR_1_NAME);
        shooter2 = hardwareMap.get(DcMotorEx.class, StrikersConfig.MOTOR_2_NAME);
        AutoFlywheel.setup(shooter1, shooter2); // shooter 1 velocity control (like teleop); shooter 2 copies its power
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(StrikersConfig.MOTOR_2_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // Turret, same setup as teleop. The turret must be at its CENTER home position when the auto starts.
        try {
            turret = hardwareMap.get(DcMotorEx.class, StrikersConfig.TURRET_NAME);
            turret.setDirection(StrikersConfig.TURRET_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setTargetPosition(0);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turret.setPower(StrikersConfig.TURRET_MAX_POWER);
        } catch (Exception e) {
            turret = null;
        }

        // Vision (Limelight 3A or Logitech C270, whichever is connected)
        LimelightShooterSubsystem vision = new LimelightShooterSubsystem(hardwareMap);

        telemetry.addData("Status", "Ready - 2 BLUE shoot flower shoot park");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            vision.stop();
            return;
        }

        double flywheelRPM = flywheelTargetRPM;

        // Look for a BLUE AprilTag for up to TAG_TIMEOUT_SEC. Stops looking as soon as one is found.
        // The path is the same whether or not a tag is found.
        boolean tagFound = false;
        ElapsedTime tagTimer = new ElapsedTime();
        while (opModeIsActive() && tagTimer.seconds() < TAG_TIMEOUT_SEC) {
            updateFlywheel(flywheelRPM); // flywheel is ON from the very first step (the gate is already open, the intake is off)
            vision.update(false); // BLUE alliance AprilTags only (red tags are ignored)
            tagFound = vision.isTargetVisible();
            telemetry.addData("AprilTag", tagFound ? "DETECTED" : "NOT DETECTED - looking");
            telemetry.addData("Time", "%.1f / %.1f s", tagTimer.seconds(), TAG_TIMEOUT_SEC);
            telemetry.addData("Tags seen", vision.getTagsSeenSummary());
            telemetry.update();
            if (tagFound) break;
            sleep(20);
        }
        vision.stop(); // done with the camera
        if (!opModeIsActive()) return;

        // Move back 1 in (the flywheel keeps spinning).
        moveAlongHeading(drive, -INITIAL_BACK_IN);

        // Wait until the flywheel is at speed (it has been spinning since the first step), up to READY_TIMEOUT_SEC.
        waitForFlywheelReady(flywheelRPM, READY_TIMEOUT_SEC, "Waiting for flywheel speed", false);

        // Intake on, then wait (gate is already open, so this is the shooting time).
        intake.setPower(SHOOT_INTAKE_POWER);   // intake at full power from here to the end
        holdFlywheel(flywheelRPM, SHOOT_WAIT_SEC, "Shooting (gate already open)");
        // The intake stays at SHOOT_INTAKE_POWER (1.0) for the rest of the auto.

        // The gate stays OPEN after the shot (no close here).

        // Turret MOTOR turns 12 deg to the left. The angle it has BEFORE this turn is remembered, so the end puts it back exactly there.
        int originalTurretTicks = (turret != null) ? turret.getCurrentPosition() : 0;
        if (turret != null) {
            double ticksPerDeg = (StrikersConfig.TURRET_TICKS_PER_REV * StrikersConfig.TURRET_GEAR_RATIO) / 360.0;
            turretTargetTicks = originalTurretTicks + (int) Math.round(TURRET_LEFT_DEG * ticksPerDeg);
            turretControl = true; // updateFlywheel() now sends this target to the turret on every loop
        }

        moveAlongHeading(drive, -EARLY_BACK_IN);   // move back 13
        shiftSideways(drive, SHIFT_LEFT_IN);       // shift left 12

        // Right lift DOWN (same position as teleop's bumper-held DOWN).
        AutoLift.set(intakeLiftRight, StrikersConfig.INTAKE_LIFT_DOWN_POS);

        // Flywheel target is lowered by FLYWHEEL_RPM_REDUCTION (25) for the rest of the auto.
        flywheelTargetRPM -= FLYWHEEL_RPM_REDUCTION;
        flywheelRPM = flywheelTargetRPM;

        moveAlongHeading(drive, SECOND_MOVE_IN);   // move forward 12
        holdFlywheel(flywheelRPM, WAIT_BEFORE_BACK_SEC, "Waiting");   // wait 2 s
        moveAlongHeading(drive, -BACK_IN);         // move back 4

        moveAlongHeading(drive, FORWARD_2_IN);     // move forward 4
        holdFlywheel(flywheelRPM, WAIT_2_SEC, "Waiting");             // wait 3 s
        moveAlongHeading(drive, -BACK_2_IN);       // move back 8

        // Right lift UP.
        AutoLift.set(intakeLiftRight, StrikersConfig.INTAKE_LIFT_UP_POS);

        // Close the gate.
        gate.setPosition(StrikersConfig.CLOSED_POSITION);

        // Turret MOTOR starts going back to the angle it had BEFORE the left turn (the original start position) now,
        // so it travels during the final shift left (same idea as 1RedCamera: the target is re-sent every loop).
        turretTargetTicks = originalTurretTicks;

        shiftSideways(drive, FINAL_SHIFT_LEFT_IN); // shift left 35

        // Make sure the turret has arrived back at its original angle before everything is stopped (waits up to 3 s).
        if (turret != null) {
            ElapsedTime turretTimer = new ElapsedTime();
            while (opModeIsActive() && Math.abs(turret.getCurrentPosition() - originalTurretTicks) > 8 && turretTimer.seconds() < 3.0) {
                updateFlywheel(flywheelTargetRPM); // also re-sends the turret target
                telemetry.addData("Turret", "returning: %d -> %d ticks", turret.getCurrentPosition(), originalTurretTicks);
                telemetry.update();
                sleep(20);
            }
        }

        stopEverything(drive, intake, gate);
    }

    /** Moves along the robot's current heading: positive = forward, negative = back. */
    private void moveAlongHeading(MecanumDrive drive, double inches) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        runWithFlywheel(
                drive.actionBuilder(here)
                        .strafeTo(new Vector2d(
                                here.position.x + inches * Math.cos(heading),
                                here.position.y + inches * Math.sin(heading)))
                        .build());
    }

    /** Sideways move with the heading held: positive = LEFT, negative = RIGHT. Left of the heading is (-sin, cos). */
    private void shiftSideways(MecanumDrive drive, double leftInches) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        runWithFlywheel(
                drive.actionBuilder(here)
                        .strafeTo(new Vector2d(
                                here.position.x - leftInches * Math.sin(heading),
                                here.position.y + leftInches * Math.cos(heading)))
                        .build());
    }

    /** Stop everything: intake, flywheel, drive and gate. */
    private void stopEverything(MecanumDrive drive, DcMotorEx intake, Servo gate) {
        smoothedTargetRPM = 0.0;
        shooter1.setPower(0.0);
        shooter2.setPower(0.0);
        intake.setPower(0.0);
        if (turret != null) turret.setPower(0.0);
        gate.setPosition(StrikersConfig.CLOSED_POSITION);
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
        telemetry.addData("Status", "Done - everything stopped");
        telemetry.update();
    }

    /** Like Actions.runBlocking, but keeps the flywheel control loop running while the action runs. */
    private void runWithFlywheel(Action action) {
        boolean running = true;
        while (opModeIsActive() && running) {
            updateFlywheel(flywheelTargetRPM);
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);
            if (StrikersConfig.DASHBOARD_ENABLED) FtcDashboard.getInstance().sendTelemetryPacket(packet);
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

    /** Runs the flywheel at targetRPM for the given time, using the same control as teleop. */
    private void holdFlywheel(double targetRPM, double seconds, String label) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            double rpm1 = updateFlywheel(targetRPM);
            telemetry.addData("Step", label);
            telemetry.addData("Time", "%.1f / %.1f s", timer.seconds(), seconds);
            telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", targetRPM, rpm1);
            telemetry.update();
            sleep(20);
        }
    }

    /** One control step, same slew limit and proportional correction as StrikersConfig. */
    private double updateFlywheel(double targetRPM) {
        // Re-send the turret target on every loop (moves, waits and the final wait), so it keeps driving to it. 0.25 power, RUN_TO_POSITION.
        if (turret != null && turretControl) {
            turret.setTargetPosition(turretTargetTicks);
            turret.setPower(StrikersConfig.TURRET_MAX_POWER);
        }
        double maxRPMChangePerLoop = 60.0;
        smoothedTargetRPM += Range.clip(targetRPM - smoothedTargetRPM,
                -maxRPMChangePerLoop, maxRPMChangePerLoop);

        if (!USE_WARRIORS_FLYWHEEL) {
            // Normal control; see AutoFlywheel
            return AutoFlywheel.update(shooter1, shooter2, smoothedTargetRPM);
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
}
