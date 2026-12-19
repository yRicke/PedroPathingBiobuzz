package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drive.PedroDrive;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelAdvanced.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Limelight.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Limelight.AprilTagObservation;
import org.firstinspires.ftc.teamcode.subsystems.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Trigger.Trigger;
import org.firstinspires.ftc.teamcode.subsystems.FlowerCollect.FlowerCollect;

/** TeleOp unico com localizacao do Pedro e ajuste final de mira pela Limelight. */
@TeleOp(name = "TeleOpFieldCentricHive", group = "TeleOpMode")
public class TeleOpFieldCentricHive extends LinearOpMode {
    // Referencial adotado para a alianca atual: X/Y em polegadas, heading em radianos.
    // Pose lancamento3 do AutoPrincipal recuada para manter 18 in de folga da parede superior.
    private static final Pose RED_HIVE_APPROACH_POSE = new Pose(60, 126, Math.toRadians(270));
    private static final Pose BLUE_HIVE_APPROACH_POSE = new Pose(84, 126, Math.toRadians(270));
    // Red usa o estacionamento do AutoPrincipal; Blue usa a posicao rotacionada 180 graus.
    private static final Pose RED_RESET_POSE = new Pose(10, 120, Math.toRadians(0));
    private static final Pose BLUE_RESET_POSE = new Pose(134, 24, Math.toRadians(180));

    private PedroDrive drive;
    private Limelight limelight;
    private Intake intake;
    private Flywheel flywheel;
    private Transfer transfer;
    private Trigger trigger;
    private FlowerCollect flowerCollect;
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        drive = new PedroDrive(follower, telemetry,
                Constants.foresightConfig.headingFeedback.get());
        intake = new Intake(hardwareMap, telemetry);
        flywheel = new Flywheel(hardwareMap, telemetry);
        transfer = new Transfer(hardwareMap, telemetry);
        trigger = new Trigger(hardwareMap, telemetry);
        trigger.setTriggerClosed();
        limelight = new Limelight(hardwareMap, telemetry);
        flowerCollect = new FlowerCollect(hardwareMap,telemetry);

        boolean selectedRedHive = false;
        boolean selectedLeftHive = true;
        boolean hiveNavigationActive = false;
        boolean previousBlueSelection = false;
        boolean previousRedSelection = false;
        boolean previousLeftSelection = false;
        boolean previousRightSelection = false;

        try {
            Pose autonomousPose = OpModeStorage.consumeAutonomousPose();
            boolean restoredFromAuto = autonomousPose != null;
            drive.resetPose(restoredFromAuto ? autonomousPose : resetPoseForAlliance(selectedRedHive));
            do {
                // Atualiza a localizacao durante INIT e preserva o heading recebido no Play.
                follower.update();
                boolean selectBlue = gamepad1.dpad_up;
                boolean selectRed = gamepad1.dpad_down;
                boolean selectLeftHive = gamepad1.dpad_left;
                boolean selectRightHive = gamepad1.dpad_right;
                if (selectBlue != selectRed) {
                    boolean allianceChanged = selectedRedHive != selectRed;
                    selectedRedHive = selectRed;
                    hiveNavigationActive = true;
                    if (!restoredFromAuto && allianceChanged) {
                        drive.resetPose(resetPoseForAlliance(selectedRedHive));
                    }
                }
                if (selectLeftHive != selectRightHive) {
                    selectedLeftHive = selectLeftHive;
                    hiveNavigationActive = true;
                }
                previousBlueSelection = selectBlue;
                previousRedSelection = selectRed;
                previousLeftSelection = selectLeftHive;
                previousRightSelection = selectRightHive;
                limelight.run(selectedLeftHive, !selectedLeftHive,
                        !selectedRedHive, selectedRedHive);
                sendInitTelemetry(restoredFromAuto, selectedRedHive, selectedLeftHive);
                idle();
            } while (opModeInInit());

            waitForStart();
            if (isStopRequested()) {
                return;
            }

            boolean previousFieldReset = gamepad1.y;
            boolean previousPoseReset = gamepad1.x;

            while (opModeIsActive()) {
                boolean selectBlue = gamepad1.dpad_up;
                boolean selectRed = gamepad1.dpad_down;
                boolean selectLeftHive = gamepad1.dpad_left;
                boolean selectRightHive = gamepad1.dpad_right;
                if (selectBlue != selectRed) {
                    if (selectBlue && !previousBlueSelection) {
                        selectedRedHive = false;
                        hiveNavigationActive = true;
                    } else if (selectRed && !previousRedSelection) {
                        selectedRedHive = true;
                        hiveNavigationActive = true;
                    }
                }
                if (selectLeftHive != selectRightHive) {
                    if (selectLeftHive && !previousLeftSelection) {
                        selectedLeftHive = true;
                        hiveNavigationActive = true;
                    } else if (selectRightHive && !previousRightSelection) {
                        selectedLeftHive = false;
                        hiveNavigationActive = true;
                    }
                }
                previousBlueSelection = selectBlue;
                previousRedSelection = selectRed;
                previousLeftSelection = selectLeftHive;
                previousRightSelection = selectRightHive;

                boolean poseReset = gamepad1.x;
                boolean fieldReset = gamepad1.y;
                if (poseReset && !previousPoseReset) {
                    drive.resetPose(resetPoseForAlliance(selectedRedHive));
                    hiveNavigationActive = false;
                } else if (fieldReset && !previousFieldReset) {
                    drive.resetFieldCentric();
                }
                previousPoseReset = poseReset;
                previousFieldReset = fieldReset;

                limelight.run(selectedLeftHive, !selectedLeftHive,
                        !selectedRedHive, selectedRedHive);
                AprilTagObservation observation = limelight.getObservation();
                boolean aimRequested = gamepad1.right_bumper;
                boolean shootRequested = gamepad1.right_trigger > 0;
                boolean manualDrive = Math.abs(gamepad1.left_stick_x) > 0.1
                        || Math.abs(gamepad1.left_stick_y) > 0.1
                        || Math.abs(gamepad1.right_stick_x) > 0.1;
                String hiveNavigationStatus = "Manual";
                if (aimRequested) {
                    hiveNavigationActive = false;
                    drive.aimVision(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                            gamepad1.right_stick_x, gamepad1.left_trigger > 0,
                            observation);
                    hiveNavigationStatus = "Mira manual";
                } else if (manualDrive) {
                    hiveNavigationActive = false;
                    drive.run(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                            gamepad1.right_stick_x, gamepad1.left_trigger > 0);
                    hiveNavigationStatus = "Cancelado pelo piloto";
                } else if (hiveNavigationActive) {
                    Pose hiveApproachPose = selectedRedHive
                            ? RED_HIVE_APPROACH_POSE : BLUE_HIVE_APPROACH_POSE;
                    // O hold de pose do Pedro corrige X/Y pela odometria; a Limelight so corrige heading.
                    drive.aimVisionHold(hiveApproachPose, observation);
                    hiveNavigationStatus = "Posicionando por odometria: "
                            + (selectedRedHive ? "HIVE vermelho" : "HIVE azul");
                } else {
                    drive.run(0, 0, 0, false);
                }
                intake.run(gamepad1.a, gamepad1.left_bumper);
                flywheel.applyRpm(2600);
                transfer.run(shootRequested, gamepad1.left_bumper);
                trigger.run(shootRequested);
                flowerCollect.run(gamepad1.b);
                drive.sendTelemetry();
                limelight.sendTelemetry();
                telemetry.addData("HIVE selecionado (G1 D-pad)",
                        (selectedRedHive ? "VERMELHO" : "AZUL") + " / "
                                + (selectedLeftHive ? "ESQUERDO" : "DIREITO"));
                telemetry.addData("Aproximacao HIVE", hiveNavigationStatus);
                Pose resetPose = resetPoseForAlliance(selectedRedHive);
                telemetry.addData("Pose de reset (in, in, rad)", resetPose);
                telemetry.addData("Alvo de odometria (in, in, rad)", selectedRedHive
                        ? RED_HIVE_APPROACH_POSE : BLUE_HIVE_APPROACH_POSE);
                intake.sendTelemetry();
                flywheel.sendTelemetry();
                transfer.sendTelemetry();
                trigger.sendTelemetry();
                flowerCollect.sendTelemetry();
                telemetry.update();
                idle();
            }
        } finally {
            try {
                drive.stop();
            } finally {
                try {
                    limelight.stop();
                } finally {
                    try {
                        transfer.offMotor();
                        intake.offMotor();
                        trigger.setTriggerClosed();
                    } finally {
                        flywheel.stopMotors();
                    }
                }
            }
        }
    }

    private Pose resetPoseForAlliance(boolean redAlliance) {
        return redAlliance ? RED_RESET_POSE : BLUE_RESET_POSE;
    }

    private void sendInitTelemetry(boolean restoredFromAuto, boolean selectedRedHive,
                                   boolean selectedLeftHive) {
        telemetry.addData("Origem da pose", restoredFromAuto ? "Final do autonomo" : "Pose de reset do time");
        telemetry.addLine("RB: mira Limelight | Sem alvo: giro manual | LT: precisao | RT: disparar");
        telemetry.addLine("A: intake | LB: inverter intake/transfer");
        telemetry.addLine("Y: frente atual dos controles | X: reset na area de estacionamento do time");
        telemetry.addLine("G1 D-pad esquerda/direita: HIVE esquerdo/direito + aproximar");
        telemetry.addLine("G1 D-pad cima/baixo: HIVE azul/vermelho");
        telemetry.addData("HIVE selecionado", "%s / %s",
                selectedRedHive ? "VERMELHO" : "AZUL",
                selectedLeftHive ? "ESQUERDO" : "DIREITO");
        telemetry.addData("Pose de reset do time (in, in, rad)", resetPoseForAlliance(selectedRedHive));
        drive.sendTelemetry();
        limelight.sendTelemetry();
        telemetry.update();
    }
}

