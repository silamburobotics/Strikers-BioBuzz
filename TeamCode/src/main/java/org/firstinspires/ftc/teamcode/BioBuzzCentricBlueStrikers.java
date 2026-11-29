package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Strikers Variant - Dedicated TeleOp OpMode for BLUE Alliance.
 * Filtered strictly to Blue Alliance AprilTags: Left (39, 40) | Right (43, 44).
 * All tunable parameters are loaded directly from StrikersConfig.
 */
@Config
@TeleOp(name = "BioBuzz Centric BLUE Strikers", group = "TeleOp")
public class BioBuzzCentricBlueStrikers extends LinearOpMode {

    public enum IntakeMode {
        STOPPED,
        FORWARD,
        REVERSE
    }

    // State variables
    private boolean isIntakeLiftUp = true;               // Default UP position
    private final ElapsedTime gateOpenTimer = new ElapsedTime();
    private boolean isGateOpen = false;                 // false = Closed, true = Open
    private boolean isShifterOpen = false;              // false = Closed, true = Open
    private boolean wasAimEngaged = false;               // was the auto-aim bumper held last loop (to freeze the turret on release)
    private double targetTurretAngle = 0.0;             // Target angle in degrees (-90.0 to +90.0)
    private double smoothedTargetRPM = 0.0;             // Slew-rate filtered target RPM
    private IntakeMode intakeMode = IntakeMode.STOPPED;

    // Hardcoded BLUE Alliance
    private final boolean isRedAlliance = false;

    // Vision Subsystem
    private LimelightShooterSubsystem visionSubsystem;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // 1. Mecanum Drive Motors
        DcMotorEx leftFront = hardwareMap.get(DcMotorEx.class, StrikersConfig.LEFT_FRONT_NAME);
        DcMotorEx leftBack = hardwareMap.get(DcMotorEx.class, StrikersConfig.LEFT_BACK_NAME);
        DcMotorEx rightFront = hardwareMap.get(DcMotorEx.class, StrikersConfig.RIGHT_FRONT_NAME);
        DcMotorEx rightBack = hardwareMap.get(DcMotorEx.class, StrikersConfig.RIGHT_BACK_NAME);

        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // 2. Intake Motor & Dual Synchronized Intake Lift Servos
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, StrikersConfig.INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Servo intakeLiftLeft;
        Servo intakeLiftRight;

        try {
            intakeLiftLeft = hardwareMap.get(Servo.class, StrikersConfig.INTAKE_LIFT_LEFT_NAME);
        } catch (Exception e) {
            intakeLiftLeft = null;
        }

        try {
            intakeLiftRight = hardwareMap.get(Servo.class, StrikersConfig.INTAKE_LIFT_RIGHT_NAME);
            if (intakeLiftRight != null) {
                intakeLiftRight.setDirection(Servo.Direction.REVERSE);
            }
        } catch (Exception e) {
            intakeLiftRight = null;
        }

        // Set initial intake lift position to UP by default
        isIntakeLiftUp = true;
        double initPos = StrikersConfig.INTAKE_LIFT_UP_POS;
        if (intakeLiftLeft != null) intakeLiftLeft.setPosition(initPos);
        if (intakeLiftRight != null) intakeLiftRight.setPosition(initPos);

        // 3. Axon Gate & Shifter Servos
        Servo axonGateServo = hardwareMap.get(Servo.class, StrikersConfig.GATE_SERVO);
        Servo shifterServo = hardwareMap.get(Servo.class, StrikersConfig.SHIFTER_SERVO);

        isGateOpen = false;
        isShifterOpen = false;
        axonGateServo.setPosition(StrikersConfig.CLOSED_POSITION);
        shifterServo.setPosition(StrikersConfig.SHIFTER_CLOSED_POSITION);

        // 4. Shooter Motors (Master M1 has encoder, Slave M2 synced to M1 power)
        DcMotorEx shooter1 = hardwareMap.get(DcMotorEx.class, StrikersConfig.MOTOR_1_NAME);
        DcMotorEx shooter2 = hardwareMap.get(DcMotorEx.class, StrikersConfig.MOTOR_2_NAME);

        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // 5. Turret Motor
        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, StrikersConfig.TURRET_NAME);
        turret.setDirection(StrikersConfig.TURRET_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(StrikersConfig.TURRET_MAX_POWER);

        // 6. Initialize Limelight Shooter Subsystem
        visionSubsystem = new LimelightShooterSubsystem(hardwareMap);

        // Wait for Start
        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("Status", "Initialized BLUE ALLIANCE STRIKERS Program!");
            telemetry.addData("Camera Hardware", visionSubsystem.getCameraName());
            telemetry.addData("Active Alliance", "BLUE ALLIANCE (Tags 39, 40, 43, 44)");
            telemetry.addData("Intake Lift State", "DEFAULT UP (Left: %.2f | Right opposite: %.2f)", StrikersConfig.INTAKE_LIFT_UP_POS, 1.0 - StrikersConfig.INTAKE_LIFT_UP_POS);
            telemetry.addData("Gate State", "CLOSED (%.2f)", StrikersConfig.CLOSED_POSITION);
            telemetry.addData("Shifter State", "CLOSED (%.2f)", StrikersConfig.SHIFTER_CLOSED_POSITION);
            telemetry.addData("Turret State", "CENTER HOME (0°)");
            telemetry.update();
            sleep(20);
        }

        boolean lastIntakeAState = false;
        boolean lastIntakeBState = false;
        boolean lastShifterAState = false;
        boolean lastShooterYState = false;
        boolean lastShooterXState = false;
        double lastFlywheelP = Double.NaN, lastFlywheelI = Double.NaN, lastFlywheelD = Double.NaN, lastFlywheelF = Double.NaN;
        double[] rpmHistory = new double[3]; // last 3 measured RPM readings (averaged for the graph)
        int rpmHistoryIndex = 0;
        boolean lowRpmMode = false; // toggled by G2.X: true = flywheel held at FLYWHEEL_LOW_RPM
        double lastIntakePower = Double.NaN;

        while (opModeIsActive()) {

            // --- Auto-Aim Control (Gamepad 2: Left Bumper / G2.LB = Hold-to-Aim; release = OFF) ---
            boolean isAutoAimEngaged = gamepad2.left_bumper;

            // Update Limelight Vision Subsystem: Camera stream & AprilTag processing ONLY run while auto-aim is engaged (saves CPU & battery)
            visionSubsystem.setCameraActive(isAutoAimEngaged);
            if (isAutoAimEngaged) {
                visionSubsystem.update(isRedAlliance);
            } else {
                visionSubsystem.resetLock();
            }

            // ==========================================
            // GAMEPAD 1: MECANUM DRIVE & INTAKE (Gamepad 1 ONLY)
            // ==========================================
            double y = StrikersConfig.INVERT_DRIVE_Y ? gamepad1.left_stick_y : -gamepad1.left_stick_y;
            double x = StrikersConfig.INVERT_STRAFE_X ? -gamepad1.left_stick_x : gamepad1.left_stick_x;
            double rx = StrikersConfig.INVERT_TURN_JOYSTICK ? -gamepad1.right_stick_x : gamepad1.right_stick_x;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
            double leftFrontPower = ((y + x + rx) / denominator) * StrikersConfig.DRIVE_POWER_SCALE;
            double leftBackPower = ((y - x + rx) / denominator) * StrikersConfig.DRIVE_POWER_SCALE;
            double rightFrontPower = ((y - x - rx) / denominator) * StrikersConfig.DRIVE_POWER_SCALE;
            double rightBackPower = ((y + x - rx) / denominator) * StrikersConfig.DRIVE_POWER_SCALE;

            leftFront.setPower(leftFrontPower);
            leftBack.setPower(leftBackPower);
            rightFront.setPower(rightFrontPower);
            rightBack.setPower(rightBackPower);

            // --- Intake Motor Control (Gamepad 1 - Button A: Forward, Button B: Reverse) ---
            if (gamepad1.a && !lastIntakeAState) {
                intakeMode = (intakeMode == IntakeMode.FORWARD) ? IntakeMode.STOPPED : IntakeMode.FORWARD;
            }
            lastIntakeAState = gamepad1.a;

            if (gamepad1.b && !lastIntakeBState) {
                intakeMode = (intakeMode == IntakeMode.REVERSE) ? IntakeMode.STOPPED : IntakeMode.REVERSE;
            }
            lastIntakeBState = gamepad1.b;

            double intakePower = 0.0;
            if (intakeMode == IntakeMode.FORWARD) {
                intakePower = StrikersConfig.INTAKE_POWER;
            } else if (intakeMode == IntakeMode.REVERSE) {
                intakePower = -StrikersConfig.INTAKE_POWER;
            }
            if (gamepad2.b) {
                // gate is open (G2.B held): slow the intake down to 0.3
                intakePower = Math.signum(intakePower) * Math.min(Math.abs(intakePower), StrikersConfig.GATE_OPEN_INTAKE_POWER);
            }

            if (intakePower != lastIntakePower) {
                intake.setPower(intakePower);
                lastIntakePower = intakePower;
            }

            // --- Synchronized Dual Intake Lift Servos Control (Gamepad 1 - Left Bumper: hold = DOWN, release = UP) ---
            isIntakeLiftUp = !gamepad1.left_bumper; // Hold left bumper = arms DOWN, release = arms UP

            double targetLiftPos = isIntakeLiftUp ? StrikersConfig.INTAKE_LIFT_UP_POS : StrikersConfig.INTAKE_LIFT_DOWN_POS;

            if (intakeLiftLeft != null) {
                intakeLiftLeft.setPosition(targetLiftPos);
            }
            if (intakeLiftRight != null) {
                intakeLiftRight.setPosition(targetLiftPos);
            }

            // ==========================================
            // GAMEPAD 2: GATE, SHIFTER & SHOOTER
            // ==========================================

            // --- Axon Gate Servo (hold G2.B = Open, release = Close; G2.X does nothing) ---
            boolean wasGateOpen = isGateOpen;
            isGateOpen = gamepad2.b;
            if (isGateOpen && !wasGateOpen) {
                gateOpenTimer.reset(); // gate just started opening: begin the kick
            }
            double targetGatePos;
            if (!isGateOpen) {
                targetGatePos = StrikersConfig.CLOSED_POSITION;
            } else if (gateOpenTimer.milliseconds() < StrikersConfig.GATE_KICK_MS) {
                targetGatePos = StrikersConfig.GATE_KICK_POSITION; // opens to the kick position first...
            } else {
                targetGatePos = StrikersConfig.OPEN_POSITION;      // ...then comes back to the open position
            }
            axonGateServo.setPosition(targetGatePos);

            // --- Shifter Servo (Gamepad 2: Button A = Toggle Open / Closed) ---
            if (gamepad2.a && !lastShifterAState) {
                isShifterOpen = !isShifterOpen;
            }
            lastShifterAState = gamepad2.a;

            double targetShifterPos = isShifterOpen ? StrikersConfig.SHIFTER_OPEN_POSITION : StrikersConfig.SHIFTER_CLOSED_POSITION;
            shifterServo.setPosition(targetShifterPos);

            // --- Turret Auto-Aim to AprilTag when active, otherwise Center Home (0.0°) ---
            double ticksPerDegree = (StrikersConfig.TURRET_TICKS_PER_REV * StrikersConfig.TURRET_GEAR_RATIO) / 360.0;
            double currentTurretAngle = turret.getCurrentPosition() / ticksPerDegree;

            if (isAutoAimEngaged && visionSubsystem.isTargetVisible()) {
                if (Math.abs(visionSubsystem.getTxError()) > LimelightShooterSubsystem.AIM_DEADBAND_DEG) {
                    targetTurretAngle = visionSubsystem.getTurretTargetAngle(currentTurretAngle);
                }
            } else if (isAutoAimEngaged) {
                targetTurretAngle = 0.0; // auto-aim held but no tag in view: center home
            } else if (wasAimEngaged) {
                targetTurretAngle = currentTurretAngle; // auto-aim just released: freeze the turret right where it is
            }
            // auto-aim OFF (and not just released): targetTurretAngle is left unchanged, so the turret stays put
            wasAimEngaged = isAutoAimEngaged;
            // Manual turret control with the joystick (same as BioBuzzMainTeleOp): Gamepad 2 right stick X, or Gamepad 1 right stick X while the G1 right trigger is held.
            // Works with or without auto-aim; the stick nudges the target angle.
            double turretStickX = (Math.abs(gamepad2.right_stick_x) > 0.1) ? gamepad2.right_stick_x
                    : ((Math.abs(gamepad1.right_stick_x) > 0.1 && gamepad1.right_trigger > 0.3) ? gamepad1.right_stick_x : 0.0);
            if (Math.abs(turretStickX) > 0.1) {
                targetTurretAngle += turretStickX * 1.5;
            }
            targetTurretAngle = Range.clip(targetTurretAngle, -StrikersConfig.TURRET_MAX_ANGLE_DEG, StrikersConfig.TURRET_MAX_ANGLE_DEG);

            int targetTurretTicks = (int) Math.round(targetTurretAngle * ticksPerDegree);
            turret.setTargetPosition(targetTurretTicks);
            turret.setPower(StrikersConfig.TURRET_MAX_POWER);

            // --- Shooter Flywheel Control (Gamepad 2: Y = Toggle ON/OFF) ---
            if (gamepad2.x && !lastShooterXState) {
                lowRpmMode = !lowRpmMode; // X toggles: 1st press = FLYWHEEL_LOW_RPM (1280), next press = back to the original RPM
            }
            lastShooterXState = gamepad2.x;
            if (gamepad2.y && !lastShooterYState) {
                StrikersConfig.FLYWHEEL_ENABLED = !StrikersConfig.FLYWHEEL_ENABLED;
            }
            lastShooterYState = gamepad2.y;

            shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
            shooter2.setDirection(StrikersConfig.MOTOR_2_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

            // Dynamic distance-based flywheel RPM calculation
            double manualBaseRPM = isShifterOpen ? StrikersConfig.FLYWHEEL_OPEN_RPM : StrikersConfig.FLYWHEEL_CLOSED_RPM;
            double currentTargetRPM;
            if (isAutoAimEngaged && visionSubsystem.isTargetVisible()) {
                currentTargetRPM = visionSubsystem.getFlywheelTargetRPM(isShifterOpen, manualBaseRPM);
            } else {
                currentTargetRPM = manualBaseRPM;
            }

            // Target RPM Slew Rate Limiter to eliminate momentum overshoot
            double desiredRPM = StrikersConfig.FLYWHEEL_ENABLED ? (lowRpmMode ? StrikersConfig.FLYWHEEL_LOW_RPM : currentTargetRPM) : 0.0;
            double maxRPMChangePerLoop = 60.0;
            smoothedTargetRPM += Range.clip(desiredRPM - smoothedTargetRPM, -maxRPMChangePerLoop, maxRPMChangePerLoop);

            // Flywheel velocity PIDF from the config (re-applied only when you change a value in Dashboard)
            if (StrikersConfig.FLYWHEEL_P != lastFlywheelP || StrikersConfig.FLYWHEEL_I != lastFlywheelI
                    || StrikersConfig.FLYWHEEL_D != lastFlywheelD || StrikersConfig.FLYWHEEL_F != lastFlywheelF) {
                shooter1.setVelocityPIDFCoefficients(StrikersConfig.FLYWHEEL_P, StrikersConfig.FLYWHEEL_I,
                        StrikersConfig.FLYWHEEL_D, StrikersConfig.FLYWHEEL_F);
                lastFlywheelP = StrikersConfig.FLYWHEEL_P; lastFlywheelI = StrikersConfig.FLYWHEEL_I;
                lastFlywheelD = StrikersConfig.FLYWHEEL_D; lastFlywheelF = StrikersConfig.FLYWHEEL_F;
            }

            // Master-Slave Synchronized Flywheel Control (M1 closed-loop, M2 follows M1 power)
            if (smoothedTargetRPM > 50.0) {
                double targetTPS = (smoothedTargetRPM / 60.0) * StrikersConfig.TICKS_PER_REV;
                shooter1.setVelocity(targetTPS);
                shooter2.setPower(shooter1.getPower());
            } else {
                shooter1.setPower(0.0);
                shooter2.setPower(0.0);
            }

            double actualTPS1 = shooter1.getVelocity();
            double actualRPM1 = Math.abs((actualTPS1 * 60.0) / StrikersConfig.TICKS_PER_REV);
            rpmHistory[rpmHistoryIndex] = actualRPM1;
            rpmHistoryIndex = (rpmHistoryIndex + 1) % rpmHistory.length;
            double avgRPM = (rpmHistory[0] + rpmHistory[1] + rpmHistory[2]) / 3.0; // smooths the coarse encoder steps (graph only)

            // ==========================================
            // TELEMETRY
            // ==========================================
            telemetry.addData("--- Alliance ---", "BLUE ALLIANCE STRIKERS (Tags 39, 40, 43, 44)");
            telemetry.addData("Mecanum Drive Powers", "LF:%.2f LB:%.2f RF:%.2f RB:%.2f",
                    leftFrontPower, leftBackPower, rightFrontPower, rightBackPower);
            telemetry.addData("Intake Motor (G1.A/B)", "%s (%.2f)", intakeMode.name(), intakePower);
            telemetry.addData("Intake Lift Arms (G1.LB)", isIntakeLiftUp ? "UP (L:%.2f | R opposite:%.2f)" : "DOWN (L:%.2f | R opposite:%.2f)",
                    targetLiftPos, 1.0 - targetLiftPos);

            telemetry.addData("--- Vision & Shooter Status ---", "");
            telemetry.addData("AprilTags in View", visionSubsystem.getTagsSeenSummary());
            if (visionSubsystem.isTargetVisible()) {
                boolean isAimed = visionSubsystem.isAimed();
                telemetry.addData("Limelight Target", "%s Tag #%d | tx: %.1f° | ty: %.1f° | Dist: %.1fin",
                        isAimed ? "[LOCKED ON TARGET - READY TO SHOOT!]" : "[ALIGNING...]",
                        visionSubsystem.getDetectedTagId(), visionSubsystem.getTx(), visionSubsystem.getTy(), visionSubsystem.getCalculatedDistanceInches());
            } else {
                telemetry.addData("Limelight Target", "[SEARCHING] Looking for BLUE tags (39, 40, 43, 44)...");
            }

            telemetry.addData("Turret Auto-Aim", "G2.LB Hold: %s (Status: %s)",
                    gamepad2.left_bumper ? "HELD" : "RELEASED",
                    isAutoAimEngaged ? "ACTIVE" : "OFF (Center Home)");
            telemetry.addData("Turret Angle", "Target: %.1f° | Current: %.1f° (%d ticks)",
                    targetTurretAngle, currentTurretAngle, turret.getCurrentPosition());
            telemetry.addData("Shooter Flywheel (G2.Y)", StrikersConfig.FLYWHEEL_ENABLED ? "RUNNING (Target: %.0f RPM)" : "STOPPED", currentTargetRPM);
            // Numeric values so FTC Dashboard can graph target vs measured RPM (use these two lines in the Graph view)
            telemetry.addData("Flywheel RPM mode (G2.X)", lowRpmMode ? "LOW (G2.X again = normal)" : "NORMAL");
            telemetry.addData("Target RPM", smoothedTargetRPM);
            telemetry.addData("Measured RPM", avgRPM);
            telemetry.addData("Shooter Motors Measured", "M1 (Master): %.1f RPM | M2 (Slave): Synced (%.0f%% Pwr)",
                    actualRPM1, shooter2.getPower() * 100.0);

            telemetry.update();
        }

        if (visionSubsystem != null) {
            visionSubsystem.stop();
        }
    }
}
