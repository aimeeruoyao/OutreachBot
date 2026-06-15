package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "OutreachRobotTeleOp", group = "LinearOpMode")
public class OutreachRobotTeleOp extends LinearOpMode {

    // --- Hardware Configuration Names ---
    private static final String FRONT_LEFT_NAME = "frontLeft";
    private static final String FRONT_RIGHT_NAME = "frontRight";
    private static final String BACK_LEFT_NAME = "backLeft";
    private static final String BACK_RIGHT_NAME = "backRight";
    private static final String OUTREACH_MOTOR_NAME = "outreachMotor";
    private static final String PINCH_SERVO_NAME = "PinchServo";

    // --- Tuning Constants (Magic Numbers) ---
    private static final double DRIVE_SPEED_SCALER = 0.85;
    private static final double MOTOR_POWER_FORWARD = 0.50;
    private static final double MOTOR_POWER_REVERSE = -0.50;
    private static final double MOTOR_POWER_STOP = 0.0;

    // Servo Positions (Scale: 0.0 to 1.0)
    private static final double SERVO_OPEN_POSITION = 1.0;
    private static final double SERVO_CLOSED_POSITION = 0.0;

    // --- Hardware Members ---
    private DcMotor frontLeft = null;
    private DcMotor frontRight = null;
    private DcMotor backLeft = null;
    private DcMotor backRight = null;
    private DcMotorEx outreachMotor = null; // Upgraded to DcMotorEx for enhanced encoder reading
    private Servo pinchServo = null;

    @Override
    public void runOpMode() {
        // 1. Initialize Hardware
        frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);
        outreachMotor = hardwareMap.get(DcMotorEx.class, OUTREACH_MOTOR_NAME);
        pinchServo = hardwareMap.get(Servo.class, PINCH_SERVO_NAME);

        // 2. Configure Motor Directions
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        outreachMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        // 3. Reset and set encoder mode for the outreach motor
        outreachMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outreachMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Keeps raw power control while reading position

        // 4. Set Zero Power Behaviors
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outreachMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Set initial starting position for the servo
        pinchServo.setPosition(SERVO_CLOSED_POSITION);

        telemetry.addData("Status", "Initialized. Ready to rock!");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // ==========================================
            // MECANUM DRIVE KINEMATICS
            // ==========================================
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

            double frontLeftPower = (y + x + rx) / denominator;
            double backLeftPower = (y - x + rx) / denominator;
            double frontRightPower = (y - x - rx) / denominator;
            double backRightPower = (y + x - rx) / denominator;

            frontLeft.setPower(frontLeftPower * DRIVE_SPEED_SCALER);
            backLeft.setPower(backLeftPower * DRIVE_SPEED_SCALER);
            frontRight.setPower(frontRightPower * DRIVE_SPEED_SCALER);
            backRight.setPower(backRightPower * DRIVE_SPEED_SCALER);

            // ==========================================
            // OUTREACH MOTOR CONTROL (Buttons A / B)
            // ==========================================
            if (gamepad1.a) {
                outreachMotor.setPower(MOTOR_POWER_FORWARD);
            } else if (gamepad1.b) {
                outreachMotor.setPower(MOTOR_POWER_REVERSE);
            } else {
                outreachMotor.setPower(MOTOR_POWER_STOP);
            }

            // ==========================================
            // PINCH SERVO CONTROL (Bumpers)
            // ==========================================
            if (gamepad1.right_bumper) {
                pinchServo.setPosition(SERVO_OPEN_POSITION);
            } else if (gamepad1.left_bumper) {
                pinchServo.setPosition(SERVO_CLOSED_POSITION);
            }

            // ==========================================
            // TELEMETRY
            // ==========================================
            telemetry.addData("Status", "Running");
            telemetry.addData("Drive Powers", "FL: %.2f | FR: %.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Outreach Power", outreachMotor.getPower());
            telemetry.addData("Outreach Position (Ticks)", outreachMotor.getCurrentPosition()); // Added encoder reading
            telemetry.addData("Servo Position", pinchServo.getPosition());
            telemetry.update();
        }
    }
}