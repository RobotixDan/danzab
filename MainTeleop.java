package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * @file MainTeleop.java
 * @brief Main driver-controlled OpMode for both alliances (replaces DraftTeleopRed / DraftTeleopBlue).
 *
 * File summary:
 *   Runs a mecanum drivetrain, an intake + transfer pair, a closed-loop velocity shooter
 *   (far / close shots), a turret, the servo1 latch, the FM1/FM2 servos and the ramp sensing
 *   system (three proximity sensors + status light that auto-stops the intake when the ramp is full).
 *
 * CONTROLS
 *
 *   GAMEPAD 1 (driver)
 *   Left stick = drive/strafe | Right stick X = rotate | Left trigger = slow mode
 *   Cross (X) = Intake + Transfer both intaking | Triangle = both reversed
 *   Circle = Intake only, TOGGLE (press once = on, press again = off) | Square = Transfer only (hold)
 *   Right bumper = far shot on/off | D-pad up = close shot on/off (toggle, same button to turn off)
 *   Right trigger = servo1 (latch) open/closed (manual toggle) | Left bumper + Circle (hold) = intake override
 *   D-pad left/right = Intake/Transfer power +/- 0.05
 *
 *   GAMEPAD 2 (turret)
 *   Right stick X = turret (stick left = negative, stick right = positive)
 *   Right bumper = FM1 + FM2 toggle (1st press = FM position A, 2nd press = FM position B, then repeats)
 *
 *   servo1 (latch, servo port 1, lets balls into the shooter): starts CLOSED. The driver
 *   opens/closes it with the right trigger. Nothing opens or closes it automatically.
 *
 *   Ramp sensors (3 of them, one per ball position on the ramp):
 *     distSensor (IntakeCounter) = bottom of ramp, true when a stack backs up to it
 *     colRight   (RampSensors)   = second position from the top
 *     colLeft    (RampSensors)   = topmost position
 *
 *   Intake auto-stop: once ALL THREE sensors detect at the same time, the intake is forced off and
 *   the Circle toggle is cleared for Cross/Circle - they stop doing anything for the intake motor
 *   until a ball leaves and the ramp is no longer full. Square bypasses this (it still runs intake +
 *   transfer together), since that's how the last pollen get fed up into the shooter. Left bumper +
 *   Circle (hold) also bypasses it, as a manual override for when a ball jams over the sensors and
 *   falsely reads as full - kept off the left trigger on purpose, since that's slow mode and the two
 *   need to work together.
 *
 *   Ramp light (servo "ledRamp"): solid on = all 3 sensors detect (ramp full); really fast flash =
 *   bottom sensor detects; mid flash = right + left detect; slow flash = only one of right/left;
 *   off = nothing detected.
 */
@TeleOp(name = "Main Teleop")
public class MainTeleop extends LinearOpMode {

    // ---------- Hardware ----------
    // Mechanisms
    private DcMotor intake1;   // config name: "Intake"
    private DcMotor intake2;   // config name: "Transfer"
    private DcMotor turret;    // config name: "tur"
    private DcMotorEx shooter; // config name: "Ultra"
    private Servo servo1;      // config name: "servo1" (latch, servo port 1)
    private Servo fm1;         // config name: "FM1"
    private Servo fm2;         // config name: "FM2"

    // Drivetrain
    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;

    private final ElapsedTime timer = new ElapsedTime();

    // ---------- Shared ----------
    private static final double POWER_STEP = 0.05;
    private static final double MAX_POWER = 1.0;

    // ---------- Intake / Transfer ----------
    // Positive power must mean "intaking" (pulling game elements into the robot).
    // If a motor spins the wrong way when it should be intaking, flip its flag.
    private static final boolean INTAKE_REVERSED = false;
    private static final boolean TRANSFER_REVERSED = false;

    // Speed setting (magnitude only). The buttons decide direction.
    private double powerSetting = 0.85;
    private boolean dpadRightPressed = false;
    private boolean dpadLeftPressed = false;

    // Intake-only toggle (circle)
    private boolean intakeOn = false;
    private boolean intakeTogglePressed = false;

    // ---------- Ramp sensors + light ----------
    private final IntakeCounter intakeCounter = new IntakeCounter();   // config name: "distSensor"
    private final RampSensors ramp = new RampSensors();                // config names: "colLeft", "colRight"
    private final RampLight rampLight = new RampLight();               // config name: "ledRamp"

    // ---------- Drivetrain ----------
    // Per-wheel direction. Each wheel must spin toward the front of the robot when pushed forward.
    // If a single wheel spins the wrong way, flip only that wheel's flag.
    private static final boolean LEFT_FRONT_REVERSED = true;
    private static final boolean LEFT_BACK_REVERSED = true;
    private static final boolean RIGHT_FRONT_REVERSED = false;
    private static final boolean RIGHT_BACK_REVERSED = true;

    private static final double DRIVE_SCALE_NORMAL = 0.7;
    private static final double DRIVE_SCALE_SLOW = 0.3;

    // ---------- Turret (gamepad 2, right stick X) ----------
    // Raw stick value goes straight to the motor.
    // If the turret creeps with the stick centred, raise this to ~0.05.
    private static final double TURRET_DEADZONE = 0.0;

    // ---------- Shooter ----------
    private static final double FAR_TARGET_VELOCITY = 1100;   // ticks/sec - right bumper
    private static final double CLOSE_TARGET_VELOCITY = 950; // ticks/sec - D-pad up. TUNE THIS.
    // PID gains + battery compensation live in ShooterController (tune them with ShooterTuner).
    private final ShooterController shooterCtrl = new ShooterController();

    private enum ShotMode { OFF, FAR, CLOSE }
    private ShotMode shotMode = ShotMode.OFF;
    private boolean shooterTogglePressed = false;   // right bumper (far shot)
    private boolean closeShotTogglePressed = false; // D-pad up (close shot)

    // ---------- servo1 (latch) - same values as the old teleop ----------
    private static final double SERVO1_OPEN = 0.0;
    private static final double SERVO1_CLOSED = 0.15;

    private boolean hoodClosed = true;              // servo1 starts closed
    private boolean servoTogglePressed = false;     // right trigger

    // ---------- FM1 / FM2 servos (gamepad 2 right bumper = toggle) ----------
    // Plain servo positions, 0.0 to 1.0. Change these numbers to tune.
    // 1st press moves to A, 2nd press moves to B, 3rd press back to A, and so on.
    // They are NOT commanded until the first press, so nothing moves at INIT or PLAY.
    private static final double FM1_POS_A = 0.0;
    private static final double FM2_POS_A = 1;
    private static final double FM1_POS_B = 0.8;
    private static final double FM2_POS_B = 0.22;

    private boolean fmAtB = true;               // starts "at B" so the first press goes to A
    private boolean fmStarted = false;          // false until the first press
    private boolean fmTogglePressed = false;    // gamepad 2 right bumper

    /**
     * @brief Entry point for the OpMode: initialises hardware, then runs the TeleOp control loop.
     *
     * Internal logic, per loop iteration:
     *   1. Drive: mecanum mix of left stick (drive/strafe) and right stick X (rotate), normalised
     *      so no wheel exceeds 1.0, then scaled by normal or slow mode.
     *   2. Intake/transfer: buttons are summed into a direction per motor and clamped to -1..+1.
     *      The ramp sensors lock out new intake when all three detect, unless overridden.
     *   3. Shooter: right bumper / D-pad up toggle far / close shots, driven by feedforward + PID
     *      in ShooterController.
     *   4. servo1 latch toggle, FM1/FM2 toggle and turret control.
     *   5. Telemetry.
     *
     * @param none This method takes no parameters (inherited from LinearOpMode).
     * @return void
     */
    @Override
    public void runOpMode() {

        // These names must match the names in your Robot Configuration exactly (case-sensitive)
        intake1 = hardwareMap.get(DcMotor.class, "Intake");
        intake2 = hardwareMap.get(DcMotor.class, "Transfer");
        turret = hardwareMap.get(DcMotor.class, "tur");
        shooter = hardwareMap.get(DcMotorEx.class, "Ultra");
        servo1 = hardwareMap.get(Servo.class, "servo1");
        fm1 = hardwareMap.get(Servo.class, "FM1");
        fm2 = hardwareMap.get(Servo.class, "FM2");
        shooterCtrl.init(hardwareMap);
        intakeCounter.init(hardwareMap);
        ramp.init(hardwareMap);
        rampLight.init(hardwareMap);

        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        // Directions
        intake1.setDirection(INTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intake2.setDirection(TRANSFER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setDirection(LEFT_FRONT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(LEFT_BACK_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(RIGHT_FRONT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(RIGHT_BACK_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // Modes
        intake1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Zero power behavior
        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Start state
        shooter.setPower(0);
        servo1.setPosition(SERVO1_CLOSED);   // servo1 starts closed

        telemetry.addLine("Ready");
        telemetry.addLine("Sticks drive | LT slow | X both in | Tri both out | Circle Intake (toggle) | Square Transfer");
        telemetry.addLine("RB far shot | D-pad Up close shot | RT servo1 | LB+Circle intake override | D-pad L/R Intake power | GP2 right stick = turret");
        telemetry.update();

        waitForStart();
        timer.reset();

        while (opModeIsActive()) {

            double dt = Math.max(timer.seconds(), 1e-3);
            timer.reset();

            // ================= DRIVE (gamepad 1) =================
            double y = -gamepad1.left_stick_y;  // forward
            double x = -gamepad1.left_stick_x;   // strafe
            double rx = gamepad1.right_stick_x; // rotate

            double frontLeftPower = y + x + rx;
            double backLeftPower = y - x + rx;
            double frontRightPower = y - x - rx;
            double backRightPower = y + x - rx;

            // Scale everything down together if any wheel would exceed 1.0,
            // otherwise diagonal driving + turning distorts the direction.
            double maxMag = Math.max(
                    Math.max(Math.abs(frontLeftPower), Math.abs(backLeftPower)),
                    Math.max(Math.abs(frontRightPower), Math.abs(backRightPower)));
            if (maxMag > 1.0) {
                frontLeftPower /= maxMag;
                backLeftPower /= maxMag;
                frontRightPower /= maxMag;
                backRightPower /= maxMag;
            }

            double driveScale = DRIVE_SCALE_NORMAL;
            if (gamepad1.left_trigger > 0.1) {
                driveScale = DRIVE_SCALE_SLOW;
            }

            leftFront.setPower(frontLeftPower * driveScale);
            leftBack.setPower(backLeftPower * driveScale);
            rightFront.setPower(frontRightPower * driveScale);
            rightBack.setPower(backRightPower * driveScale);

            // ================= INTAKE / TRANSFER (gamepad 1) =================
            if (gamepad1.dpad_right && !dpadRightPressed) {
                powerSetting += POWER_STEP;
                dpadRightPressed = true;
            } else if (!gamepad1.dpad_right) {
                dpadRightPressed = false;
            }

            if (gamepad1.dpad_left && !dpadLeftPressed) {
                powerSetting -= POWER_STEP;
                dpadLeftPressed = true;
            } else if (!gamepad1.dpad_left) {
                dpadLeftPressed = false;
            }

            powerSetting = Math.max(0, Math.min(MAX_POWER, powerSetting));
            powerSetting = Math.round(powerSetting / POWER_STEP) * POWER_STEP;

            // gamepad1.cross is the PlayStation X button. gamepad1.x is the same button as square.
            boolean bothIn = gamepad1.cross;
            boolean bothOut = gamepad1.triangle;
            boolean transferOnly = gamepad1.square;

            // Hold Left bumper + Circle together to force the intake on even if the ramp sensors
            // say it's full. A ball sometimes jams over the sensors and reads as a full ramp when
            // it isn't, so this lets the driver push past a false "full".
            // Deliberately NOT on the left trigger - that's slow mode, and intaking/slowing down
            // often need to happen together, so they can't share a button.
            boolean intakeOverride = gamepad1.circle && gamepad1.left_bumper;

            // Circle toggles the intake on/off (press once = on, press again = off). Skipped
            // while the override combo is held, so holding LB+Circle doesn't also flip the
            // persistent toggle.
            if (gamepad1.circle && !intakeTogglePressed && !gamepad1.left_bumper) {
                intakeOn = !intakeOn;
                intakeTogglePressed = true;
            } else if (!gamepad1.circle) {
                intakeTogglePressed = false;
            }

            // Ramp sensors: the ramp is "full" only when ALL THREE detect at the same time
            // (bottom distSensor + colRight + colLeft). Then stop pulling MORE pollen in via
            // Cross/Circle - clear the Circle toggle too, so it doesn't silently resume the
            // instant a ball leaves without the driver pressing anything.
            // Square and the override above both bypass this: they're for moving pollen that's
            // already in the robot (feeding the last ones into the shooter / clearing a jam),
            // not for collecting new ones, so "full" shouldn't block them.
            intakeCounter.update();
            ramp.update();
            boolean bottomDetected = intakeCounter.isFull();
            boolean rightDetected = ramp.rightBall();
            boolean leftDetected = ramp.leftBall();
            boolean intakeFull = bottomDetected && rightDetected && leftDetected;

            rampLight.update(bottomDetected, rightDetected, leftDetected);

            if (intakeFull && !intakeOverride) {
                intakeOn = false;
            }

            // Each motor adds up the buttons that apply to it, then clamps to -1..+1.
            // Conflicting buttons cancel out (e.g. X + Triangle = stopped).
            double intakeDir = 0;
            if (intakeOverride) {
                intakeDir += 1;
            } else if ((bothIn || intakeOn) && !intakeFull) {
                intakeDir += 1;
            }
            if (transferOnly) intakeDir += 1;   // Square also assists the intake, so the last pollen can still feed up into the shooter even while "full"
            if (bothOut) intakeDir -= 1;

            double transferDir = 0;
            if (bothIn || transferOnly) transferDir += 1;
            if (bothOut) transferDir -= 1;

            double intakePower = Math.max(-1, Math.min(1, intakeDir)) * powerSetting;
            double transferPower = Math.max(-1, Math.min(1, transferDir)) * powerSetting;

            intake1.setPower(intakePower);
            intake2.setPower(transferPower);

            // ================= SHOOTER (right bumper = far shot, D-pad up = close shot) =================
            // Each button toggles its own shot on/off. Pressing one while the other is already
            // running switches straight to the new target rather than stacking/fighting.
            if (gamepad1.right_bumper && !shooterTogglePressed) {
                shotMode = (shotMode == ShotMode.FAR) ? ShotMode.OFF : ShotMode.FAR;
                shooterTogglePressed = true;
                shooterCtrl.reset();
            } else if (!gamepad1.right_bumper) {
                shooterTogglePressed = false;
            }

            if (gamepad1.dpad_up && !closeShotTogglePressed) {
                shotMode = (shotMode == ShotMode.CLOSE) ? ShotMode.OFF : ShotMode.CLOSE;
                closeShotTogglePressed = true;
                shooterCtrl.reset();
            } else if (!gamepad1.dpad_up) {
                closeShotTogglePressed = false;
            }

            double rawVel = shooter.getVelocity();
            double shooterOutput = 0;
            boolean shooterRunning = shotMode != ShotMode.OFF;

            if (shooterRunning) {
                double target = (shotMode == ShotMode.FAR) ? FAR_TARGET_VELOCITY : CLOSE_TARGET_VELOCITY;
                // Feedforward + PID, scaled for the current battery voltage
                shooterOutput = shooterCtrl.update(target, rawVel, dt);
                shooter.setPower(shooterOutput);
            } else {
                shooter.setPower(0);
            }

            // ================= servo1 (latch) - manual only =================
            // Right trigger toggles open/closed. Skipped while Circle is also held (same as the
            // old teleop).
            if (gamepad1.right_trigger_pressed && !servoTogglePressed && !gamepad1.circle) {
                hoodClosed = !hoodClosed;
                servoTogglePressed = true;
            } else if (!gamepad1.right_trigger_pressed) {
                servoTogglePressed = false;
            }

            if (hoodClosed) {
                servo1.setPosition(SERVO1_CLOSED);
            } else {
                servo1.setPosition(SERVO1_OPEN);
            }

            // ================= FM1 / FM2 (gamepad 2 right bumper = toggle) =================
            if (gamepad2.right_bumper && !fmTogglePressed) {
                fmAtB = !fmAtB;
                fmStarted = true;
                fmTogglePressed = true;
                fm1.setPosition(fmAtB ? FM1_POS_B : FM1_POS_A);
                fm2.setPosition(fmAtB ? FM2_POS_B : FM2_POS_A);
            } else if (!gamepad2.right_bumper) {
                fmTogglePressed = false;
            }

            // ================= TURRET (gamepad 2, right stick X) =================
            // Stick left = negative power, stick right = positive power.
            double stick = gamepad2.right_stick_x;
            double turretPower = (Math.abs(stick) < TURRET_DEADZONE) ? 0 : stick;

            turret.setPower(turretPower);

            // ================= TELEMETRY =================
            telemetry.addData("Drive scale", "%.1f", driveScale);
            telemetry.addData("Intake power", "%.2f", intakePower);
            telemetry.addData("Transfer power", "%.2f", transferPower);
            telemetry.addData("Intake toggle (circle)", intakeOn ? "ON" : "OFF");
            telemetry.addData("Ramp bottom (cm)", "%.2f  detected=%b", intakeCounter.lastDistanceCm, bottomDetected);
            telemetry.addData("Ramp right (cm)", "%.2f  detected=%b", ramp.rightCm, rightDetected);
            telemetry.addData("Ramp left (cm)", "%.2f  detected=%b", ramp.leftCm, leftDetected);
            telemetry.addData("Intake full (all 3)", !intakeFull ? "no" : (intakeOverride ? "YES (overridden)" : "YES - intake locked out"));
            telemetry.addData("Intake/Transfer setting", "%.2f", powerSetting);
            telemetry.addLine();
            telemetry.addData("Shooter", shotMode);
            telemetry.addData("Target", shooterRunning ? (shotMode == ShotMode.FAR ? FAR_TARGET_VELOCITY : CLOSE_TARGET_VELOCITY) : 0);
            telemetry.addData("Raw vel", rawVel);
            telemetry.addData("Filtered vel", shooterCtrl.getFilteredVel());
            telemetry.addData("Shooter power", "%.2f", shooterOutput);
            telemetry.addData("Battery V", "%.2f", shooterCtrl.getVoltage());
            telemetry.addData("servo1 (latch)", hoodClosed ? "CLOSED" : "OPEN");
            telemetry.addData("FM1/FM2", !fmStarted ? "not commanded yet" : (fmAtB ? "position B" : "position A"));
            telemetry.addLine();
            telemetry.addData("Turret power", "%.2f", turretPower);
            telemetry.addData("Turret encoder", turret.getCurrentPosition());
            telemetry.addData("Loop ms", "%.1f", dt * 1000);
            telemetry.update();
        }

        intake1.setPower(0);
        intake2.setPower(0);
        turret.setPower(0);
        shooter.setPower(0);
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
        rampLight.off();
    }
}
