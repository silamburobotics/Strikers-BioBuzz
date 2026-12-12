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
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * SHOOTING TEST auto. Use it to tune the flywheel speed and the shot, the same way every run.
 *
 * Flywheel on (gate already open) -> wait FLYWHEEL_WAIT_SEC (2 s)
 *   -> intake on, gate open for GATE_OPEN_TIME_SEC (1 s) = the shot -> gate closed, intake off -> move back 4 in -> stop everything.
 *
 * The flywheel RPM is FLYWHEEL_RPM, or the battery-based RPM when FLYWHEEL_RPM is 0.
 * While it runs, the driver station shows target / measured RPM. After the shot it shows the lowest and highest RPM seen during the shot.
 * The turret is not touched: set it to the angle you want to test before pressing Start.
 */
@Config
@Autonomous(name = "AutoTestShooting", group = "Auto")
public class AutoTestShooting extends LinearOpMode {

    public static double FLYWHEEL_RPM = 0.0;          // 0 = battery-based RPM (like the other autos); otherwise this fixed RPM
    public static double FLYWHEEL_WAIT_SEC = 2.0;     // flywheel on, gate already open, intake off: wait for spin-up
    public static double GATE_OPEN_TIME_SEC = 1.0;    // intake on and gate open this long = the shot
    public static double BACK_IN = 4.0;               // move back after the shot
    public static boolean SHIFTER_OPEN = false;       // false = shifter closed (like the autos), true = open

    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private double smoothedTargetRPM = 0.0;
    private boolean trackingShot = false;             // true while the shot window is being measured
    private double shotMinRPM = Double.MAX_VALUE;
    private double shotMaxRPM = 0.0;
    private double lastTargetRPM = 0.0;

    @Override
    public void runOpMode() {
        double rpm = (FLYWHEEL_RPM > 0.0) ? FLYWHEEL_RPM : StrikersConfig.getBatteryAdjustedRPM(hardwareMap);

        // Drive (Road Runner + Pinpoint)
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

        // Intake
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, StrikersConfig.INTAKE_NAME);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Gate starts OPEN. Shifter set from SHIFTER_OPEN.
        Servo gate = hardwareMap.get(Servo.class, StrikersConfig.GATE_SERVO);
        Servo shifter = hardwareMap.get(Servo.class, StrikersConfig.SHIFTER_SERVO);
        gate.setPosition(StrikersConfig.OPEN_POSITION);
        shifter.setPosition(SHIFTER_OPEN ? StrikersConfig.SHIFTER_OPEN_POSITION : StrikersConfig.SHIFTER_CLOSED_POSITION);

        // Flywheels (same control as the other autos)
        shooter1 = hardwareMap.get(DcMotorEx.class, StrikersConfig.MOTOR_1_NAME);
        shooter2 = hardwareMap.get(DcMotorEx.class, StrikersConfig.MOTOR_2_NAME);
        AutoFlywheel.setup(shooter1, shooter2);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(StrikersConfig.MOTOR_2_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        telemetry.addData("Status", "Ready - shooting test");
        telemetry.addData("Flywheel RPM", "%.0f (%s)", rpm, FLYWHEEL_RPM > 0.0 ? "fixed" : "battery");
        telemetry.addData("Battery", "%.2f V", StrikersConfig.readBatteryVolts(hardwareMap));
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // 1. Flywheel on, gate already open.
        updateFlywheel(rpm);
        // 2. Wait for spin-up.
        holdFlywheel(rpm, FLYWHEEL_WAIT_SEC, "Spinning up");

        // 3. Intake on, gate open: the shot. The lowest / highest RPM are recorded during this time.
        intake.setPower(StrikersConfig.INTAKE_POWER);
        trackingShot = true;
        holdFlywheel(rpm, GATE_OPEN_TIME_SEC, "Shooting (gate open)");
        trackingShot = false;
        gate.setPosition(StrikersConfig.CLOSED_POSITION);
        intake.setPower(0.0);

        // 4. Move back.
        moveAlongHeading(drive, -BACK_IN, rpm);

        // Stop everything, then keep showing the result until the auto ends.
        stopEverything(drive, intake);
        while (opModeIsActive()) {
            telemetry.addData("Status", "Done - everything stopped");
            telemetry.addData("Flywheel target RPM", "%.0f", lastTargetRPM);
            telemetry.addData("Shot RPM", "min %.0f | max %.0f | drop %.0f", shotMinRPM == Double.MAX_VALUE ? 0.0 : shotMinRPM, shotMaxRPM,
                    shotMinRPM == Double.MAX_VALUE ? 0.0 : shotMaxRPM - shotMinRPM);
            telemetry.update();
            sleep(50);
        }
    }

    /** Moves along the robot's current heading: positive = forward, negative = back. The flywheel keeps running during the move. */
    private void moveAlongHeading(MecanumDrive drive, double inches, double rpm) {
        if (!opModeIsActive()) return;
        Pose2d here = drive.localizer.getPose();
        double heading = here.heading.toDouble();
        Action action = drive.actionBuilder(here)
                .strafeTo(new Vector2d(
                        here.position.x + inches * Math.cos(heading),
                        here.position.y + inches * Math.sin(heading)))
                .build();
        boolean running = true;
        while (opModeIsActive() && running) {
            updateFlywheel(rpm);
            TelemetryPacket packet = new TelemetryPacket();
            running = action.run(packet);
            if (StrikersConfig.DASHBOARD_ENABLED) FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
    }

    /** Runs the flywheel at targetRPM for the given time, with telemetry. */
    private void holdFlywheel(double targetRPM, double seconds, String label) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            double rpm1 = updateFlywheel(targetRPM);
            if (trackingShot) {
                shotMinRPM = Math.min(shotMinRPM, rpm1);
                shotMaxRPM = Math.max(shotMaxRPM, rpm1);
            }
            telemetry.addData("Step", label);
            telemetry.addData("Time", "%.1f / %.1f s", timer.seconds(), seconds);
            telemetry.addData("Flywheel RPM", "target %.0f | measured %.0f", targetRPM, rpm1);
            telemetry.update();
            sleep(20);
        }
    }

    /** One control step: same 60 RPM per loop target slew and the same velocity control as the other autos. */
    private double updateFlywheel(double targetRPM) {
        lastTargetRPM = targetRPM;
        double maxRPMChangePerLoop = 60.0;
        smoothedTargetRPM += Range.clip(targetRPM - smoothedTargetRPM, -maxRPMChangePerLoop, maxRPMChangePerLoop);
        return AutoFlywheel.update(shooter1, shooter2, smoothedTargetRPM);
    }

    /** Stop everything: flywheel, intake and drive. The gate is left closed. */
    private void stopEverything(MecanumDrive drive, DcMotorEx intake) {
        smoothedTargetRPM = 0.0;
        shooter1.setPower(0.0);
        shooter2.setPower(0.0);
        intake.setPower(0.0);
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(0, 0), 0));
    }
}
