package org.firstinspires.ftc.teamcode.TeleOp.testes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelAdvanced.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Trigger.Trigger;

/** TeleOp para avaliar a precisao dos lancamentos em diferentes RPM. */
@TeleOp(name = "RPM Teste", group = "TeleOp")
public class RPMTeste extends LinearOpMode {
    private static final int RPM_STEP_LARGE = 100;
    private static final int RPM_STEP_SMALL = 10;
    private static final int MIN_RPM = 1;

    @Override
    public void runOpMode() {
        Flywheel flywheel = new Flywheel(hardwareMap, telemetry);
        Intake intake = new Intake(hardwareMap, telemetry);
        Transfer transfer = new Transfer(hardwareMap, telemetry);
        Trigger trigger = new Trigger(hardwareMap, telemetry);

        int targetRpm = (int) Flywheel.BASE_RPM;
        boolean intakeEnabled = false;
        boolean previousUp = false;
        boolean previousDown = false;
        boolean previousLeft = false;
        boolean previousRight = false;
        boolean previousIntakeButton = false;

        intake.offMotor();
        transfer.offMotor();
        trigger.setTriggerClosed();

        telemetry.addLine("Setas: RPM | A: intake | RT: transfer e trigger");
        telemetry.update();

        try {
            waitForStart();
            if (isStopRequested()) return;

            while (opModeIsActive()) {
                boolean up = gamepad1.dpad_up;
                boolean down = gamepad1.dpad_down;
                boolean left = gamepad1.dpad_left;
                boolean right = gamepad1.dpad_right;

                if (up != down) {
                    if (up && !previousUp) targetRpm += RPM_STEP_LARGE;
                    else if (down && !previousDown) targetRpm -= RPM_STEP_LARGE;
                }
                if (left != right) {
                    if (left && !previousLeft) targetRpm -= RPM_STEP_SMALL;
                    else if (right && !previousRight) targetRpm += RPM_STEP_SMALL;
                }
                targetRpm = Math.max(MIN_RPM,
                        Math.min((int) Flywheel.MAX_RPM, targetRpm));

                boolean intakeButton = gamepad1.a;
                if (intakeButton && !previousIntakeButton) {
                    intakeEnabled = !intakeEnabled;
                }
                previousIntakeButton = intakeButton;

                boolean feedRequested = gamepad1.right_trigger > 0;
                flywheel.run(targetRpm);
                intake.run(intakeButton, false);
                transfer.run(feedRequested);
                trigger.run(feedRequested);

                telemetry.addData("RPM alvo", targetRpm);
                telemetry.addData("RPM medida", "%.0f", flywheel.getRPM());
                telemetry.addData("Intake (A)", intakeEnabled ? "Ligado" : "Desligado");
                telemetry.addData("Transfer + Trigger (RT)", feedRequested ? "Ligado" : "Desligado");
                telemetry.addLine("↑ +100 RPM | ↓ -100 RPM | → +10 RPM | ← -10 RPM");
                telemetry.addLine("A alterna intake | segure RT para alimentar/disparar");
                telemetry.update();
                idle();

                previousUp = up;
                previousDown = down;
                previousLeft = left;
                previousRight = right;
            }
        } finally {
            flywheel.stopMotors();
            intake.offMotor();
            transfer.offMotor();
            trigger.setTriggerClosed();
        }
    }
}
