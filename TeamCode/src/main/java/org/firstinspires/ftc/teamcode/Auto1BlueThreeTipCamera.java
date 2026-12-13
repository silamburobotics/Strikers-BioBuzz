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
 * Opening: flywheel on (gate open) -> wait until at speed (max 1) -> back 1 -> intake on at full power, wait 1 -> gate closed -> back 9 -> shift right 50
 *   -> lift DOWN -> forward 7 -> wait 0.5 -> back 2 -> wait 0.5 -> lift UP -> stop intake -> turret 35 deg right -> forward 5 -> shift left 16 -> start intake -> look for a BLUE AprilTag during that move (up to 12 s from its start).
 * Found:     flywheel +70 RPM -> gate open, wait 2 -> gate closed -> back 34 -> turn cw 90 -> lift DOWN -> forward 12
 *   -> wait 1 -> back 12 -> lift UP -> turn anticlockwise 90 -> forward 34 -> gate open, wait 2 -> gate closed
 *   -> intake off -> turret back to its original angle -> back 60 -> shift right 18.
 * Not found: intake off -> turret back to its original angle -> back 75 -> shift right 18.
 * The turret auto-aims at the MIDDLE of the blue LEFT (39,40) and RIGHT (43,44) tag sets when both are visible (re-centers to 0 deg if the tags are lost). Turret must start centered.
 * Intake and flywheel run to the end. Flywheel RPM is fixed at 2350 in this file (not from the battery).
 */
@Config
@Autonomous(name = "1BlueThreeTipCamera", group = "Auto")
public class Auto1BlueThreeTipCamera extends LinearOpMode {

    public static double FLYWHEEL_RPM = 2350.0;       // fixed flywheel speed for this auto only (not from the battery)
    private double flywheelTargetRPM = FLYWHEEL_RPM;

    public static double TAG_TIMEOUT_SEC = 12.0;       // look for a blue AprilTag for up to this long
    public static boolean AIM_AT_MIDPOINT = true;     // aim between the LEFT and RIGHT blue tag sets (false = aim at the single closest tag)
    public static double TAG_LOST_RECENTER_SEC = 0.3;  // tag lost this long -> turret re-centers to 0 deg (like teleop)
    public static boolean AUTO_AIM_ENABLED = true;    // turret auto-aims at the BLUE AprilTag whenever it is visible (set false to disable)

    // Opening (both outcomes)
    public static double SPINUP_WAIT_SEC = 1.0;   // wait for spin-up, flywheel running (now the LONGEST wait: it ends early when the flywheel is at speed)

    // ---- Shooting-consistency control copied from the Warriors repo (Auto1Red). true = use it; false = the normal AutoFlywheel control ----
    public static boolean USE_WARRIORS_FLYWHEEL = true;
    public static double W_KV = 0.00025;              // power per RPM at 12 V (the "base" power)
    public static double W_KS = 0.0;                  // small constant power to overcome friction
    public static double W_KP = 0.001;                // extra power per RPM of error (100 RPM low -> +0.10 power)
    public static double W_KI = 0.0005;               // removes the last bit of steady error
    public static double I_ZONE_RPM = 150.0;          // only build up KI when within this many RPM of target
    public static double READY_TOLERANCE_RPM = 25.0;  // wait-until-at-speed: measured RPM must be within +/- this of target...
    public static double READY_HOLD_MS = 200.0;       // ...continuously for this long
    public static double READY_TIMEOUT_SEC = 1.5;     // longest wait before the later shots (never get stuck)
    public static double SHOOT_WAIT_SEC = 1.0;
    public static double SHOOT_INTAKE_POWER = 1.0;    // intake power for the first shot only; full power again after the gate closes
    public static double INITIAL_BACK_IN = 1.0;       // move back this far after the flywheel is at speed, before the shot
    public static double OPEN_BACK_IN = 9.0;
    public static double OPEN_SHIFT_RIGHT_IN = 50.0;
    public static double OPEN_FORWARD_IN = 7.0;
    public static double OPEN_WAIT_SEC = 0.5;        // wait after the forward move
    public static double OPEN_NUDGE_BACK_IN = 2.0;   // small move back before the lift goes UP
    public static double OPEN_WAIT_2_SEC = 0.5;      // wait after that small move back, before the lift UP
    public static double OPEN_FORWARD_2_IN = 5.0;     // forward after lift UP / intake stop, before the shift left
    public static double OPEN_SHIFT_LEFT_IN = 16.0;

    // Tag FOUND (turn sign: + = anticlockwise, - = clockwise)
    public static double F_RPM_INCREASE = 70.0;       // tag found: flywheel RPM raised by this much for the rest of the auto
    public static double F_GATE_WAIT_SEC = 2.0;
    public static double F_TURRET_RIGHT_DEG = 35.0;   // tag found: the turret MOTOR turns this far RIGHT first (and goes back to its original angle at the end)
    public static double F_BACK_1_IN = 34.0;
    public static double F_TURN_1_DEG = -90.0;        // clockwise 90
    public static double F_FORWARD_1_IN = 12.0;
    public static double F_WAIT_1_SEC = 1.0;
    public static double F_BACK_2_IN = 12.0;
    public static double F_TURN_2_DEG = 90.0;         // anticlockwise 90
    public static double F_FORWARD_3_IN = 34.0;
    public static double F_GATE_2_WAIT_SEC = 2.0;
    public static double F_BACK_3_IN = 60.0;
    public static double F_SHIFT_RIGHT_4_IN = 18.0;

    // Tag NOT found (intake off, then the same exit moves as the end of the found path)
    public static double N_BACK_IN = 75.0;
    public static double N_SHIFT_RIGHT_2_IN = 18.0;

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
    private DcMotorEx intakeMotor;                      // intake motor, driven from updateFlywheel()
    private boolean intakeOn = false;                    // intake requested ON (full power, except during the first shot)
    private boolean intakeShotMode = false;              // true only during the first shot: intake runs at SHOOT_INTAKE_POWER
    private boolean gateIsOpen = true;                   // gate starts OPEN
    private double lastIntakePower = Double.NaN;
    private double manualTurretAngle = 0.0;              // fixed turret angle used while manualTurret is true
    private double originalTurretAngle = 0.0;             // turret angle (deg) before the 35 deg right turn; the turret goes back here at the end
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
        intakeMotor = intake;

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
        updateFlywheel(rpm);                                                  // 1. flywheel on, gate already open
        waitForFlywheelReady(rpm, SPINUP_WAIT_SEC, "Spinning up", true);      // 2. wait until the flywheel is at speed (at most SPINUP_WAIT_SEC)
        moveAlongHeading(drive, -INITIAL_BACK_IN);                            // 3. move 1 in back
        intakeShotMode = true;                                                //    first shot: intake at SHOOT_INTAKE_POWER (0.5)
        setIntake(true);                                                      // 4. intake on
        holdFlywheel(rpm, SHOOT_WAIT_SEC, "Shooting (gate already open)");    //    wait while shooting
        gate.setPosition(StrikersConfig.CLOSED_POSITION);                     // 5. gate closed
        gateIsOpen = false;
        intakeShotMode = false;                                               //    intake back to full power
        applyIntake();
        moveAlongHeading(drive, -OPEN_BACK_IN);                               // 6. back 9 (after the gate is closed)
        shiftSideways(drive, -OPEN_SHIFT_RIGHT_IN);                           // 6. shift right
        liftDown(intakeLiftRight);                                            // 7. right lift DOWN
        moveAlongHeading(drive, OPEN_FORWARD_IN);                             // 8. forward
        holdFlywheel(rpm, OPEN_WAIT_SEC, "Waiting");                          // 9. wait 0.5 s
        moveAlongHeading(drive, -OPEN_NUDGE_BACK_IN);                         //    move back 2 in
        holdFlywheel(rpm, OPEN_WAIT_2_SEC, "Waiting");                        //    wait 0.5 s
        liftUp(intakeLiftRight);                                              // 10. right lift UP
        setIntake(false);                                                     //     stop intake
        // Turret MOTOR turns 35 deg to the RIGHT so the camera has a better view of the AprilTag. Auto-aim stops and the turret holds this angle.
        // Its original angle is remembered, so the end of the auto can put it back exactly there.
        if (turret != null) {
            double ticksPerDeg = (StrikersConfig.TURRET_TICKS_PER_REV * StrikersConfig.TURRET_GEAR_RATIO) / 360.0;
            originalTurretAngle = turret.getCurrentPosition() / ticksPerDeg;
            manualTurretAngle = originalTurretAngle - F_TURRET_RIGHT_DEG;
            manualTurret = true;
        }
        moveAlongHeading(drive, OPEN_FORWARD_2_IN);                           //     forward 5
        // 11. shift left, looking for the BLUE AprilTag WHILE driving (the search window starts now).
        ElapsedTime tagTimer = new ElapsedTime();
        searchingTag = true;
        shiftSideways(drive, OPEN_SHIFT_LEFT_IN);
        if (opModeIsActive()) setIntake(true); // start intake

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
            // Flywheel target is raised by F_RPM_INCREASE (70) for the rest of the auto.
            flywheelTargetRPM += F_RPM_INCREASE;
            rpm = flywheelTargetRPM;
            waitForFlywheelReady(rpm, READY_TIMEOUT_SEC, "Recovering speed", false);
            gate.setPosition(StrikersConfig.OPEN_POSITION);
            gateIsOpen = true;
            holdFlywheel(rpm, F_GATE_WAIT_SEC, "Tag found: gate open");
            gate.setPosition(StrikersConfig.CLOSED_POSITION);
            gateIsOpen = false;
            moveAlongHeading(drive, -F_BACK_1_IN);
            turnDegrees(drive, F_TURN_1_DEG);
            liftDown(intakeLiftRight);
            moveAlongHeading(drive, F_FORWARD_1_IN);
            holdFlywheel(rpm, F_WAIT_1_SEC, "Waiting");
            moveAlongHeading(drive, -F_BACK_2_IN);
            liftUp(intakeLiftRight);
            turnDegrees(drive, F_TURN_2_DEG);                  // turn anticlockwise 90
            moveAlongHeading(drive, F_FORWARD_3_IN);           // forward 34
            waitForFlywheelReady(rpm, READY_TIMEOUT_SEC, "Recovering speed", false);
            if (opModeIsActive()) { gate.setPosition(StrikersConfig.OPEN_POSITION); gateIsOpen = true; }
            holdFlywheel(rpm, F_GATE_2_WAIT_SEC, "Gate open (shot)");
            gate.setPosition(StrikersConfig.CLOSED_POSITION);
            gateIsOpen = false;
            setIntake(false);                                  // intake off
            if (turret != null) manualTurretAngle = originalTurretAngle; // turret MOTOR goes back to the angle it had before the 35 deg right turn (moves during the next two moves)
            moveAlongHeading(drive, -F_BACK_3_IN);             // back 60
            shiftSideways(drive, -F_SHIFT_RIGHT_4_IN);         // shift right 18
        } else {
            // ---------- Tag NOT found ----------
            setIntake(false);                                  // intake off
            if (turret != null) manualTurretAngle = originalTurretAngle; // turret MOTOR goes back to the angle it had before the 35 deg right turn (moves during the next two moves)
            moveAlongHeading(drive, -N_BACK_IN);               // back 75
            shiftSideways(drive, -N_SHIFT_RIGHT_2_IN);         // shift right 18
        }

        // Intake and flywheel keep running until the period ends.
        while (opModeIsActive()) {
            double rpm1 = updateFlywheel(rpm);
            telemetry.addData("Status", tagFound ? "Tag found - done, flywheel running" : "No tag - done, flywheel running");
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
    private void setIntake(boolean on) {
        intakeOn = on;
        applyIntake();
    }

    /** Intake runs at the normal full power whenever it is ON (it is NOT slowed while the gate is open). */
    private void applyIntake() {
        if (intakeMotor == null) return;
        double p = !intakeOn ? 0.0
                : (intakeShotMode ? SHOOT_INTAKE_POWER : StrikersConfig.INTAKE_POWER); // full power, except the first shot
        if (p != lastIntakePower) {
            intakeMotor.setPower(p);
            lastIntakePower = p;
        }
    }

    private double updateFlywheel(double targetRPM) {
        applyIntake();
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
