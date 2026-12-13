package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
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
 * BLUE alliance, Start 1: shoot, move, look for a BLUE AprilTag, then run the Tag Found or Tag Not Found path.
 *
 * Opening: flywheel on (gate open, 2350 RPM) -> back 1 -> wait until at speed (max 1) -> intake on at full power, wait 1.5 -> back 9 -> gate closed -> shift right 50
 *   -> lift DOWN -> forward 7.5 -> wait 0.5 -> back 2 -> wait 0.5 -> lift UP -> turret 35 deg right -> forward 5 -> shift left 20 -> start intake -> look for a BLUE AprilTag during that move (up to 2 s from its start).
 * Found:     turret 35 deg back left -> shift left 28 -> gate open, wait 1 -> shift right 34 -> gate closed -> back 34 -> turn cw 90 -> lift DOWN -> forward 12
 *   -> wait 1 -> back 12 -> lift UP -> shift right 44 -> forward 16.
 * Not found: turret 35 deg back left -> flywheel -30 RPM -> back 95 -> shift left 16 -> turn 180 -> turret motor to 23 deg left (no auto-aim) -> lift DOWN -> forward 19 -> gate open, wait 2.5 -> forward 5 -> gate open, wait 2.5
 *   -> back 3 -> forward 3 (shake) -> wait 1 -> back 20 -> lift UP -> turret back to 0 -> turn cw 65 -> back 30.
 * During the search the turret is held 35 deg right (no auto-aim) so the camera sees the tags; after that the turret is held at its original angle.
 * Turret must start centered. Intake and flywheel run to the end. Flywheel RPM is fixed at 2350 in this file (not from the battery); the intake runs at full power.
 */
@Config
@Autonomous(name = "1BlueCamera", group = "Auto")
public class Auto1BlueCamera extends LinearOpMode {

    public static double FLYWHEEL_RPM = 2350.0;       // fixed flywheel speed for this auto only (not from the battery)
    private double flywheelTargetRPM = FLYWHEEL_RPM;

    public static double TAG_TIMEOUT_SEC = 2.0;       // look for a blue AprilTag for up to this long
    public static boolean AIM_AT_MIDPOINT = true;     // aim between the LEFT and RIGHT blue tag sets (false = aim at the single closest tag)
    public static double TAG_LOST_RECENTER_SEC = 0.3;  // tag lost this long -> turret re-centers to 0 deg (like teleop)
    public static boolean AUTO_AIM_ENABLED = true;    // turret auto-aims at the BLUE AprilTag whenever it is visible (set false to disable)

    // Opening (both outcomes)
    public static double SPINUP_WAIT_SEC = 1.0;   // wait for spin-up, flywheel running (now the LONGEST wait: it ends early when the flywheel is at speed)

    // ---- TEST: shooting-consistency control copied from the Warriors repo (Auto1Red). true = use it; false = the normal AutoFlywheel control ----
    public static boolean USE_WARRIORS_FLYWHEEL = true;
    public static double W_KV = 0.00025;              // power per RPM at 12 V (the "base" power)
    public static double W_KS = 0.0;                  // small constant power to overcome friction
    public static double W_KP = 0.001;                // extra power per RPM of error (100 RPM low -> +0.10 power)
    public static double W_KI = 0.0005;               // removes the last bit of steady error
    public static double I_ZONE_RPM = 150.0;          // only build up KI when within this many RPM of target
    public static double READY_TOLERANCE_RPM = 25.0;  // wait-until-at-speed: measured RPM must be within +/- this of target...
    public static double READY_HOLD_MS = 200.0;       // ...continuously for this long
    public static double READY_TIMEOUT_SEC = 1.0;     // longest wait before the second shot (never get stuck)
    public static double SHOOT_WAIT_SEC = 1.5;
    public static double SHOOT_INTAKE_POWER = 1.0;    // intake power for the first shot only; full power (StrikersConfig.INTAKE_POWER) after the gate closes
    public static double OPEN_TURRET_RIGHT_DEG = 35.0; // turret MOTOR turns this far RIGHT after the intake stops, so the camera sees the tags; turns back (left) after the search
    public static double INITIAL_BACK_IN = 1.0;       // first move: back this far while the flywheel starts
    public static double OPEN_BACK_IN = 9.0;
    public static double OPEN_SHIFT_RIGHT_IN = 50.0;
    public static boolean LIFT_DOWN_WITH_SHIFT = true; // true = the right lift goes DOWN at the START of the shift right (same time); false = after the shift
    public static double OPEN_FORWARD_IN = 7.5;
    public static double OPEN_WAIT_SEC = 0.5;        // wait after the forward move
    public static double OPEN_NUDGE_BACK_IN = 2.0;   // small move back before the lift goes UP
    public static double OPEN_WAIT_2_SEC = 0.5;      // wait after that small move back, before the lift UP
    public static double OPEN_FORWARD_2_IN = 5.0;     // forward after lift UP / intake stop, before the shift left
    public static double OPEN_SHIFT_LEFT_IN = 20.0;

    // Tag FOUND (turn sign: + = anticlockwise, - = clockwise)
    public static double F_SHIFT_LEFT_0_IN = 28.0;    // tag found: shift left before the gate opens
    public static double F_GATE_WAIT_SEC = 1.0;
    public static double F_SHIFT_RIGHT_1_IN = 34.0;
    public static double F_BACK_1_IN = 34.0;
    public static double F_TURN_1_DEG = -90.0;        // clockwise 90
    public static double F_FORWARD_1_IN = 12.0;
    public static double F_WAIT_1_SEC = 1.0;
    public static double F_BACK_2_IN = 12.0;
    public static double F_SHIFT_RIGHT_2_IN = 44.0;
    public static double F_FORWARD_2_IN = 16.0;

    // Tag NOT found
    public static double N_BACK_IN = 95.0;
    public static double N_SHIFT_LEFT_1_IN = 16.0;
    public static double N_TURN_DEG = 180.0;          // rotate 180 (anticlockwise)
    public static double N_FORWARD_1_IN = 19.0;
    public static double N_FORWARD_2_IN = 5.0;        // forward between the two second-shot gate-opens
    public static double N_GATE_WAIT_SEC = 2.5;
    public static double N_SHAKE_BACK_IN = 3.0;       // one shake after the second shot, to loosen balls: back this far...
    public static double N_SHAKE_FORWARD_IN = 3.0;    // ...then forward this far
    public static double N_SHAKE_WAIT_SEC = 1.0;      // wait after the shake, before the move back 20
    public static double N_BACK_2_IN = 20.0;
    public static double N_TURN_2_DEG = -65.0;        // clockwise 65
    public static double N_BACK_3_IN = 30.0;
    public static double NOT_FOUND_TURRET_ANGLE_DEG = 23.0; // not-found path: the turret MOTOR moves to this fixed angle from 0 (+ = left, - = right), instead of auto-aim. If it turns the wrong way, make it negative
    public static double SECOND_SHOT_RPM_REDUCTION = 30.0; // flywheel RPM lowered by this much from the long move back in this path onward

    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private double smoothedTargetRPM = 0.0;
    private VoltageSensor battery;                       // Warriors-style control: battery compensation
    private double wIntegral = 0.0, wVolts = 12.0;
    private final ElapsedTime wLoopTimer = new ElapsedTime();
    private final ElapsedTime wVoltTimer = new ElapsedTime();
    private boolean tagFound = false;                    // latched true as soon as a blue tag is seen (only during the search window)
    private boolean searchingTag = false;                // true while the tag search window is open
    private LimelightShooterSubsystem vision;
    private DcMotorEx turret;                            // null if the turret is not in the robot configuration
    private double originalTurretAngle = 0.0;            // turret angle (deg) before the right turn; the turret goes back here after the search
    private double manualTurretAngle = 0.0;              // fixed turret angle used while manualTurret is true
    private boolean manualTurret = false;               // true = turret motor goes to a fixed angle (not-found path), auto-aim is ignored
    private double targetTurretAngle = 0.0;              // degrees, 0 = center home
    private final ElapsedTime tagLostTimer = new ElapsedTime(); // time since the aim target was last seen

    @Override
    public void runOpMode() {
        StrikersConfig.applyTelemetrySettings(telemetry);
        // Flywheel speed from battery voltage (read once at init; 2860 if unreadable)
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

        // Vision (Limelight 3A or Logitech C270, whichever is connected). Stays on for the whole auto so the turret can aim.
        vision = new LimelightShooterSubsystem(hardwareMap);

        telemetry.addData("Status", "Ready - BLUE Start 1 shoot garden shoot flower shoot park");
        telemetry.addData("Flywheel RPM (fixed)", "%.0f", flywheelTargetRPM);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            vision.stop();
            return;
        }

        double rpm = flywheelTargetRPM;

        // ---------- Opening (both outcomes) ----------
        updateFlywheel(rpm);                                                  // 1. flywheel on (battery speed), gate already open
        moveAlongHeading(drive, -INITIAL_BACK_IN);                            //    move 1 in back (the flywheel keeps spinning up)
        waitForFlywheelReady(rpm, SPINUP_WAIT_SEC, "Spinning up", true);      // 2. wait until the flywheel is at speed (at most SPINUP_WAIT_SEC)
        intake.setPower(SHOOT_INTAKE_POWER);                                  // 3. intake on (full power)
        holdFlywheel(rpm, SHOOT_WAIT_SEC, "Shooting (gate already open)");    //    wait while shooting
        moveAlongHeading(drive, -OPEN_BACK_IN);                               // 4. back 10 (gate still open, flywheel keeps running)
        gate.setPosition(StrikersConfig.CLOSED_POSITION);                     // 5. gate closed
        intake.setPower(StrikersConfig.INTAKE_POWER);                         //    intake at full power
        if (LIFT_DOWN_WITH_SHIFT) liftDown(intakeLiftRight);                  // 7. right lift DOWN starts moving now, while the robot shifts right
        shiftSideways(drive, -OPEN_SHIFT_RIGHT_IN);                           // 6. shift right
        if (!LIFT_DOWN_WITH_SHIFT) liftDown(intakeLiftRight);                 // 7. (old order) right lift DOWN after the shift
        moveAlongHeading(drive, OPEN_FORWARD_IN);                             // 8. forward
        holdFlywheel(rpm, OPEN_WAIT_SEC, "Waiting");                          // 9. wait 0.5 s
        moveAlongHeading(drive, -OPEN_NUDGE_BACK_IN);                         //    move back 2 in
        holdFlywheel(rpm, OPEN_WAIT_2_SEC, "Waiting");                        //    wait 0.5 s
        liftUp(intakeLiftRight);                                              // 10. lift UP (after the wait)
        // (the intake is NOT stopped here: it keeps running at full power)
        // Turret MOTOR turns 35 deg to the RIGHT so the camera has a better view of the AprilTags. Auto-aim stops and the turret holds this angle.
        // Its original angle is remembered, so it can be put back exactly there after the search.
        if (turret != null) {
            double ticksPerDeg = (StrikersConfig.TURRET_TICKS_PER_REV * StrikersConfig.TURRET_GEAR_RATIO) / 360.0;
            originalTurretAngle = turret.getCurrentPosition() / ticksPerDeg;
            manualTurretAngle = originalTurretAngle - OPEN_TURRET_RIGHT_DEG;
            manualTurret = true;
        }
        moveAlongHeading(drive, OPEN_FORWARD_2_IN);                           //     forward 5
        // 11. shift left, looking for the BLUE AprilTag WHILE driving (the search window starts now).
        ElapsedTime tagTimer = new ElapsedTime();
        searchingTag = true;
        shiftSideways(drive, OPEN_SHIFT_LEFT_IN);
        if (opModeIsActive()) intake.setPower(StrikersConfig.INTAKE_POWER); // start intake (full power)

        // ---------- Keep looking for a BLUE AprilTag if it was not seen during the move ----------
        // The total search window is TAG_TIMEOUT_SEC from the start of the shift left, so no extra wait if the move took longer.
        while (opModeIsActive() && !tagFound && tagTimer.seconds() < TAG_TIMEOUT_SEC) {
            updateFlywheel(rpm); // also updates the camera and turret aim (BLUE tags only)
            telemetry.addData("AprilTag", tagFound ? "DETECTED" : "NOT DETECTED - looking");
            telemetry.addData("Time", "%.1f / %.1f s", tagTimer.seconds(), TAG_TIMEOUT_SEC);
            telemetry.addData("Tags seen", vision.getTagsSeenSummary());
            telemetry.addData("Tag sets seen", vision.getTagSetSummary());
            telemetry.update();
            if (tagFound) break;
            sleep(20);
        }
        searchingTag = false;
        if (!opModeIsActive()) {
            vision.stop();
            return;
        }

        if (tagFound) {
            // ---------- Tag FOUND ----------
            if (turret != null) manualTurretAngle = originalTurretAngle;  // turret MOTOR turns 35 deg back LEFT (to its original angle)
            shiftSideways(drive, F_SHIFT_LEFT_0_IN);                       // shift left 28 (the turret travels during this move)
            waitForFlywheelReady(rpm, READY_TIMEOUT_SEC, "Recovering speed", false);
            gate.setPosition(StrikersConfig.OPEN_POSITION);
            holdFlywheel(rpm, F_GATE_WAIT_SEC, "Tag found: gate open");
            shiftSideways(drive, -F_SHIFT_RIGHT_1_IN);
            gate.setPosition(StrikersConfig.CLOSED_POSITION);
            moveAlongHeading(drive, -F_BACK_1_IN);
            turnDegrees(drive, F_TURN_1_DEG);
            liftDown(intakeLiftRight);
            moveAlongHeading(drive, F_FORWARD_1_IN);
            holdFlywheel(rpm, F_WAIT_1_SEC, "Waiting");
            moveAlongHeading(drive, -F_BACK_2_IN);
            liftUp(intakeLiftRight);
            shiftSideways(drive, -F_SHIFT_RIGHT_2_IN);
            moveAlongHeading(drive, F_FORWARD_2_IN);
        } else {
            // ---------- Tag NOT found ----------
            if (turret != null) manualTurretAngle = originalTurretAngle;  // turret MOTOR turns 35 deg back LEFT (to its original angle)
            // Flywheel target is lowered by SECOND_SHOT_RPM_REDUCTION (30) for the long move back and for the rest of the auto.
            flywheelTargetRPM -= SECOND_SHOT_RPM_REDUCTION;
            rpm = flywheelTargetRPM;
            moveAlongHeading(drive, -N_BACK_IN);
            shiftSideways(drive, N_SHIFT_LEFT_1_IN);
            turnDegrees(drive, N_TURN_DEG);
            manualTurretAngle = NOT_FOUND_TURRET_ANGLE_DEG;
            manualTurret = true; // turret MOTOR moves to the fixed angle from 0 (no hand turning); auto-aim is off for the rest of the auto
            liftDown(intakeLiftRight);
            moveAlongHeading(drive, N_FORWARD_1_IN);
            if (opModeIsActive()) gate.setPosition(StrikersConfig.OPEN_POSITION);
            holdFlywheel(rpm, N_GATE_WAIT_SEC, "Gate open (second shot)");
            moveAlongHeading(drive, N_FORWARD_2_IN);                          // forward 5 (the gate stays open)
            if (opModeIsActive()) gate.setPosition(StrikersConfig.OPEN_POSITION);
            holdFlywheel(rpm, N_GATE_WAIT_SEC, "Gate open (second shot)");
            moveAlongHeading(drive, -N_SHAKE_BACK_IN);                        // one shake: back 3 ...
            moveAlongHeading(drive, N_SHAKE_FORWARD_IN);                      // ... forward 3 (gets loose balls moving)
            holdFlywheel(rpm, N_SHAKE_WAIT_SEC, "Waiting after shake");         // wait 1 s
            moveAlongHeading(drive, -N_BACK_2_IN);
            liftUp(intakeLiftRight);
            manualTurretAngle = 0.0; // turret MOTOR goes back to the 0 deg home position
            turnDegrees(drive, N_TURN_2_DEG);
            moveAlongHeading(drive, -N_BACK_3_IN);
        }

        // Intake and flywheel keep running until the period ends.
        while (opModeIsActive()) {
            double rpm1 = updateFlywheel(rpm);
            telemetry.addData("Status", tagFound ? "Tag found - done, intake and flywheel running" : "No tag - done, intake and flywheel running");
            telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", rpm, rpm1);
            telemetry.update();
            sleep(20);
        }
        vision.stop(); // done with the camera
    }

    private void liftDown(Servo lift) {
        if (lift != null && opModeIsActive()) AutoLift.set(lift, StrikersConfig.INTAKE_LIFT_DOWN_POS);
    }

    private void liftUp(Servo lift) {
        if (lift != null && opModeIsActive()) AutoLift.set(lift, StrikersConfig.INTAKE_LIFT_UP_POS);
    }

    /** Moves the robot along its current heading: positive = forward, negative = back. */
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

    /** Turn in place: positive = anticlockwise, negative = clockwise. */
    private void turnDegrees(MecanumDrive drive, double degrees) {
        if (!opModeIsActive()) return;
        runWithFlywheel(
                drive.actionBuilder(drive.localizer.getPose())
                        .turn(Math.toRadians(degrees))
                        .build());
    }

    /** Like Actions.runBlocking, but keeps the flywheel control loop (and camera / turret aim) running while the action runs. */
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

    /**
     * Updates the camera (BLUE tags only) and points the turret between the LEFT and RIGHT tag sets (AIM_AT_MIDPOINT),
     * or at the single closest tag. If it cannot aim (tags lost for TAG_LOST_RECENTER_SEC) the turret RE-CENTERS to 0 deg, like teleop.
     * During the search window it also latches tagFound.
     */
    private void updateAim() {
        if (vision == null) return;
        vision.update(false); // BLUE alliance AprilTags only (red tags are ignored)
        boolean visible = vision.isTargetVisible();
        if (searchingTag && !tagFound && visible) tagFound = true;

        if (turret == null) return;
        double tpd = (StrikersConfig.TURRET_TICKS_PER_REV * StrikersConfig.TURRET_GEAR_RATIO) / 360.0;
        if (manualTurret) {
            targetTurretAngle = Range.clip(manualTurretAngle, -StrikersConfig.TURRET_MAX_ANGLE_DEG, StrikersConfig.TURRET_MAX_ANGLE_DEG);
            turret.setTargetPosition((int) Math.round(targetTurretAngle * tpd));
            turret.setPower(StrikersConfig.TURRET_MAX_POWER);
            return;
        }
        if (!AUTO_AIM_ENABLED) return;
        double ticksPerDegree = (StrikersConfig.TURRET_TICKS_PER_REV * StrikersConfig.TURRET_GEAR_RATIO) / 360.0;
        double currentAngle = turret.getCurrentPosition() / ticksPerDegree;
        boolean canAim;
        if (AIM_AT_MIDPOINT) {
            // Aim at the middle of the LEFT and RIGHT tag sets (needs both sets visible).
            canAim = vision.hasBothTagSets();
            if (canAim) targetTurretAngle = vision.getTurretTargetAngleToMidpoint(currentAngle);
        } else {
            canAim = visible;
            if (canAim && Math.abs(vision.getTxError()) > LimelightShooterSubsystem.AIM_DEADBAND_DEG) {
                targetTurretAngle = vision.getTurretTargetAngle(currentAngle);
            }
        }
        if (canAim) {
            tagLostTimer.reset();
        } else if (tagLostTimer.seconds() > TAG_LOST_RECENTER_SEC) {
            targetTurretAngle = 0.0; // tag lost: re-center to 0 deg, same as teleop
        }
        targetTurretAngle = Range.clip(targetTurretAngle, -StrikersConfig.TURRET_MAX_ANGLE_DEG, StrikersConfig.TURRET_MAX_ANGLE_DEG);
        turret.setTargetPosition((int) Math.round(targetTurretAngle * ticksPerDegree));
        turret.setPower(StrikersConfig.TURRET_MAX_POWER);
    }

    /** One control step, same slew limit and proportional correction as StrikersConfig. */
    private double updateFlywheel(double targetRPM) {
        updateAim(); // camera + turret aim runs in every loop (moves, waits and the final loop)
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
