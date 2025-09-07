package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Autonomous(name = "Drivetrain + Sensor Test", group = "Testing")
public class Test extends LinearOpMode {

    private DcMotor leftMotor;
    private DcMotor rightMotor;
    private ColorSensor colorSensor;
    private DistanceSensor distanceSensor;

    @Override
    public void runOpMode() {

        // Initialize hardware
        leftMotor = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");

        colorSensor = hardwareMap.get(ColorSensor.class, "colorSensor");
        distanceSensor = hardwareMap.get(DistanceSensor.class, "distanceSensor");

        // Reverse one motor if needed so forward stick moves robot forward
        rightMotor.setDirection(DcMotor.Direction.REVERSE);

        telemetry.addLine("Initialized. Ready to start");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {


            leftMotor.setPower(1);
            rightMotor.setPower(1);

            // Get sensor values
            int red = colorSensor.red();
            int green = colorSensor.green();
            int blue = colorSensor.blue();
            double distance = distanceSensor.getDistance(DistanceUnit.CM);

            // Display on driver station
            telemetry.addData("Motors", "L: %.2f, R: %.2f", 1.0, 1.0);
            telemetry.addData("Color", "R:%d G:%d B:%d", red, green, blue);
            telemetry.addData("Distance (cm)", "%.2f", distance);
            telemetry.update();
        }
    }
}
