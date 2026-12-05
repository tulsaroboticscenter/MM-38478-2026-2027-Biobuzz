package org.firstinspires.ftc.teamcode.opModes.Teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name="Field Centric TeleOp", group="Linear OpMode")
public class FieldCentricTeleop extends LinearOpMode {

    private final ElapsedTime runtime = new ElapsedTime();

    // ---------------- Hardware ----------------
    private DcMotor frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private DcMotorEx barrel, barreltwo;
    private DcMotor intake, intaketwo;
    private GoBildaPinpointDriver pinpoint;

    // ---------------- Pinpoint setup (CHANGE to match your robot) ----------------
    // Offsets are only used for X/Y position. Field-centric driving only uses
    // heading (from the Pinpoint's built-in IMU), so these don't affect driving.
    //   X offset: how far LEFT (+) / RIGHT (-) of center the FORWARD-measuring pod is
    //   Y offset: how far FORWARD (+) / BACK (-) of center the SIDEWAYS-measuring pod is
    static final double PINPOINT_X_OFFSET_MM = 0.0;
    static final double PINPOINT_Y_OFFSET_MM = 0.0;
    static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;   // or goBILDA_SWINGARM_POD
    static final GoBildaPinpointDriver.EncoderDirection X_POD_DIR = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIR = GoBildaPinpointDriver.EncoderDirection.FORWARD;

    // How long the robot must sit still while the Pinpoint IMU recalibrates.
    static final long IMU_RECAL_MS = 300;

    // Mecanum strafing is a little weaker than driving straight; this evens it out.
    static final double STRAFE_GAIN = 1.1;

    // ---------------- Barrel shooter RPM settings ----------------
    static final double BARREL_TICKS_PER_REV = 28.0;   // goBILDA 6000 RPM
    static final double BARREL_RPM_INIT      = 2900;
    static final double BARREL_RPM_MIN       = 2000;
    static final double BARREL_RPM_MAX       = 3500;
    static final double BARREL_RPM_TOLERANCE = 100;    // for the "AT SPEED" indicator

    // ---------------- State ----------------
    private double headingOffset = 0;      // Pinpoint heading that counts as "away from driver"
    private boolean fieldCentric = true;
    private String intakeFlag = "Off";
    private String lastReset = "At start";

    @Override
    public void runOpMode() {

        // ---- Hardware map ----
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "back_right_drive");

        barrel    = hardwareMap.get(DcMotorEx.class, "barrel_motor");
        barreltwo = hardwareMap.get(DcMotorEx.class, "barreltwo_motor");
        intake    = hardwareMap.get(DcMotor.class, "intake_motor");
        intaketwo = hardwareMap.get(DcMotor.class, "intaketwo_motor");

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // ---- Drive setup ----
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        // ---- Shooter setup ----
        barrel.setDirection(DcMotor.Direction.REVERSE);
        barreltwo.setDirection(DcMotor.Direction.FORWARD);
        barrel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        barreltwo.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        barrel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        barreltwo.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        barrel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        barreltwo.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // ---- Pinpoint setup ----
        pinpoint.setOffsets(PINPOINT_X_OFFSET_MM, PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(POD_TYPE);
        pinpoint.setEncoderDirections(X_POD_DIR, Y_POD_DIR);
        pinpoint.resetPosAndIMU();   // robot must sit still for a moment while this calibrates
        sleep(IMU_RECAL_MS);
        pinpoint.update();
        resetHeading();

        // ---- INIT loop ----
        // "Forward" is re-zeroed until START, so whichever way the robot faces
        // when START is pressed counts as "away from the driver".
        while (opModeInInit()) {
            pinpoint.update();
            resetHeading();

            telemetry.addLine("Field Centric TeleOp");
            telemetry.addLine("Point robot AWAY from drivers before START.");
            telemetry.addLine("TRIANGLE = full IMU reset   OPTIONS = quick reset");
            telemetry.addLine("SHARE = field/robot centric");
            telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
            telemetry.addData("Heading", "%.1f deg", Math.toDegrees(getHeading()));
            telemetry.update();
        }

        if (isStopRequested()) return;
        resetHeading();
        runtime.reset();

        double barrelRPM = BARREL_RPM_INIT;
        boolean barrelOn = false;
        boolean optionsLast = false;
        boolean triangleLast = false;
        boolean shareLast = false;

        while (opModeIsActive()) {

            pinpoint.update();   // read the Pinpoint every loop

            // ---- TRIANGLE: full IMU reset (recalibrate gyro + zero heading) ----
            boolean triangleNow = gamepad1.triangle;
            if (triangleNow && !triangleLast) {
                fullImuReset();
            }
            triangleLast = triangleNow;

            // ---- OPTIONS: quick heading reset (no pause) ----
            boolean optionsNow = gamepad1.options;
            if (optionsNow && !optionsLast) {
                resetHeading();
                lastReset = String.format("Quick reset @ %.0f s", runtime.seconds());
                gamepad1.rumble(200);
            }
            optionsLast = optionsNow;

            // ---- SHARE: toggle field / robot centric ----
            boolean shareNow = gamepad1.share;
            if (shareNow && !shareLast) fieldCentric = !fieldCentric;
            shareLast = shareNow;

            // ---- Driving ----
            double y   = -gamepad1.left_stick_y;   // forward
            double x   =  gamepad1.left_stick_x;   // right
            double yaw =  gamepad1.right_stick_x;  // turn (clockwise +)

            double axial, lateral;
            if (fieldCentric) {
                // Rotate the stick direction by the robot's heading so "forward" on the
                // stick is always away from the driver. Pinpoint heading is + counter-clockwise.
                double h = getHeading();
                lateral = x * Math.cos(-h) - y * Math.sin(-h);
                axial   = x * Math.sin(-h) + y * Math.cos(-h);
            } else {
                lateral = x;
                axial   = y;
            }
            lateral *= STRAFE_GAIN;

            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;

            // Normalize so no motor is asked for more than 1.0
            double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));
            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }

            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);

            // ---- Shooter (same as your TeleOp) ----
            // Square: barrel on    Cross: barrel off
            if (gamepad2.square || gamepad1.square) {
                barrelOn = true;
            } else if (gamepad2.cross || gamepad1.cross) {
                barrelOn = false;
            }

            barrelRPM = Math.max(BARREL_RPM_MIN, Math.min(BARREL_RPM_MAX, barrelRPM));

            if (barrelOn) {
                setBarrelRPM(barrelRPM);
            } else {
                setBarrelRPM(0);
            }

            // ---- Primary intake (same as your TeleOp) ----
            // Right trigger: reverse (while held)   Left bumper: on   Right bumper: off
            if (gamepad1.right_trigger_pressed) {
                intakeFlag = "Reverse";
            } else if (gamepad1.left_bumper) {
                intakeFlag = "Forward";
            } else if (gamepad1.right_bumper) {
                intakeFlag = "Off";
            } else if (!intakeFlag.equals("Forward")) {
                intakeFlag = "Off";
            }

            if (intakeFlag.equals("Reverse")) {
                intake.setPower(-1);
            } else if (intakeFlag.equals("Forward")) {
                intake.setPower(1);
            } else {
                intake.setPower(0);
            }

            // ---- Secondary intake (same as your TeleOp) ----
            // Dpad down: feed (and primary on)   Dpad left: reverse
            if (gamepad1.dpad_down) {
                intaketwo.setPower(1);
                intake.setPower(1);
            } else if (gamepad1.dpad_left) {
                intaketwo.setPower(-1);
            } else {
                intaketwo.setPower(0);
            }

            // ---- Telemetry ----
            Pose2D pose = pinpoint.getPosition();
            double rpm1 = getRPM(barrel);
            double rpm2 = getRPM(barreltwo);
            boolean atSpeed = barrelOn
                    && Math.abs(rpm1 - barrelRPM) <= BARREL_RPM_TOLERANCE
                    && Math.abs(rpm2 - barrelRPM) <= BARREL_RPM_TOLERANCE;

            telemetry.addData("Drive mode", fieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
            telemetry.addData("Heading", "%.1f deg", Math.toDegrees(getHeading()));
            telemetry.addData("Last reset", lastReset);
            telemetry.addLine("TRIANGLE = full IMU reset   OPTIONS = quick reset");
            telemetry.addData("Position", "X %.1f in, Y %.1f in",
                    pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH));
            telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
            telemetry.addLine();
            telemetry.addData("Barrel", barrelOn ? "ON" : "OFF");
            telemetry.addData("Target RPM", "%.0f", barrelRPM);
            telemetry.addData("Barrel RPM", "%.0f / %.0f", rpm1, rpm2);
            telemetry.addData("Ready to shoot", atSpeed ? "AT SPEED" : "spinning up...");
            telemetry.addData("Intake", intakeFlag);
            telemetry.update();
        }
    }

    // ===================== Heading helpers =====================

    /** Robot heading in radians relative to "away from driver" (+ = counter-clockwise). */
    private double getHeading() {
        double raw = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
        return angleWrap(raw - headingOffset);
    }

    /** Make the robot's current direction count as "away from the driver". */
    private void resetHeading() {
        headingOffset = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
    }

    /**
     * Full IMU reset: stop the drive, recalibrate the Pinpoint's gyro while the
     * robot sits still, then make the current direction "away from the driver".
     */
    private void fullImuReset() {
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);

        telemetry.addLine(">> Recalibrating IMU... hold still");
        telemetry.update();

        pinpoint.recalibrateIMU();
        sleep(IMU_RECAL_MS);
        pinpoint.update();
        resetHeading();

        lastReset = String.format("Full IMU reset @ %.0f s", runtime.seconds());
        gamepad1.rumbleBlips(2);   // two short buzzes = done
    }

    /** Keep an angle between -PI and +PI. */
    private double angleWrap(double rad) {
        while (rad > Math.PI)   rad -= 2 * Math.PI;
        while (rad <= -Math.PI) rad += 2 * Math.PI;
        return rad;
    }

    // ===================== Barrel RPM helpers =====================

    private void setBarrelRPM(double rpm) {
        double ticksPerSec = rpm * BARREL_TICKS_PER_REV / 60.0;
        barrel.setVelocity(ticksPerSec);
        barreltwo.setVelocity(ticksPerSec);
    }

    private double getRPM(DcMotorEx motor) {
        return motor.getVelocity() * 60.0 / BARREL_TICKS_PER_REV;
    }
}