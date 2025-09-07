package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Autonomous(name = "EliminarConosOdo", group = "Challenge")
public class Stuart extends LinearOpMode {

    DcMotor leftMotor, rightMotor;
    ColorSensor colorSensor;
    DistanceSensor distSensor;
    IMU imu;
    UdpPoseSender poseSender;

    // parámetros del robot
    double wheelRadius = 0.06; // 5 cm
    double ticksPerRev = 288; // según motor/encoder
    double wheelBase = 0.11;   // 30 cm entre ruedas

    // pose del robot
    double x = 0, y = 0, th = 0;
    int lastLeft = 0, lastRight = 0;
    int conosEliminados = 0;

    ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {
        leftMotor  = hardwareMap.get(DcMotor.class, "leftMotor");
        rightMotor = hardwareMap.get(DcMotor.class, "rightMotor");
        colorSensor = hardwareMap.get(ColorSensor.class, "colorSensor");
        distSensor = hardwareMap.get(DistanceSensor.class, "distanceSensor");
        imu = hardwareMap.get(IMU.class, "imu");

        poseSender = new UdpPoseSender("192.168.43.158", 5005, 10);

        // Reset encoders
        leftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);

        waitForStart();
        runtime.reset();

        for (int campo = 0; campo < 2; campo++) {
            recorrerCampo();

            if (campo == 0) {
                irAlPasillo();
                cruzarAlOtroCampo();
            }
        }

        stopMotors();
        telemetry.addData("FIN", "Tiempo=%.1f seg, Conos=%d",
                runtime.seconds(), conosEliminados);
        telemetry.update();
    }

    /** Actualiza odometría usando encoders e IMU */
    private void updateOdometry() {
        int leftPos = leftMotor.getCurrentPosition();
        int rightPos = rightMotor.getCurrentPosition();

        int dL = leftPos - lastLeft;
        int dR = rightPos - lastRight;

        lastLeft = leftPos;
        lastRight = rightPos;

        double distL = 2 * Math.PI * wheelRadius * dL / ticksPerRev;
        double distR = 2 * Math.PI * wheelRadius * dR / ticksPerRev;
        double ds = (distL + distR) / 2.0;

        // heading desde IMU
        th = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // actualizar posición
        x += ds * Math.cos(th);
        y += ds * Math.sin(th);

        poseSender.publishIfDue(x, y, th);
    }

    private void recorrerCampo() {
        boolean haciaArriba = true;
        double paso = 0.40; // ancho de barrido

        for (double posX = 0.2; posX < 1.22; posX += paso) {
            moverASiguienteFila(posX, haciaArriba);
            haciaArriba = !haciaArriba;
            if (tiempoExcedido()) return;
        }
    }

    private void moverASiguienteFila(double targetX, boolean up) {
        double targetY = up ? 1.0 : 0.2;

        while (opModeIsActive() && Math.abs(y - targetY) > 0.05) {
            drive(0.3, 0.3);
            verificarCono();
            verificarLinea();
            updateOdometry();
            if (tiempoExcedido()) return;
        }
        stopMotors();
    }

    private void verificarCono() {
        if (distSensor.getDistance(DistanceUnit.CM) < 25) {
            drive(0.4, 0.4);
            sleep(1000);
            conosEliminados++;
            retroceder();
        }
    }

    private void verificarLinea() {
        if (isBlackLine()) {
            retroceder();
            girar(90);
        }
    }

    private boolean isBlackLine() {
        return colorSensor.alpha() < 90;
    }

    private void irAlPasillo() {
        moverASiguienteFila(1.2, true);
    }

    private void cruzarAlOtroCampo() {
        drive(0.3, 0.3);
        sleep(2000);
        stopMotors();
    }

    private void retroceder() {
        drive(-0.3, -0.3);
        sleep(500);
        stopMotors();
    }

    private void girar(int deg) {
        drive(0.3, -0.3);
        sleep(deg * 10);
        stopMotors();
        updateOdometry();
    }

    private void drive(double l, double r) {
        leftMotor.setPower(l);
        rightMotor.setPower(r);
    }

    private void stopMotors() { drive(0, 0); }

    private boolean tiempoExcedido() {
        return runtime.seconds() > 300;
    }
}
