package org.firstinspires.ftc.teamcode.TeleOp.testes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.ColorResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drive.Drive;

import java.util.List;

/**
 * Segue o maior alvo de cor retornado pela Limelight 3A.
 * Configure a pipeline TARGET_PIPELINE_INDEX na Limelight para detectar a cor desejada.
 */
@TeleOp(name = "Target Test", group = "TeleOp")
public class TargetTest extends LinearOpMode {
    private static final String LIMELIGHT_NAME = "limelight";
    // Escolha aqui o indice da pipeline de Color Tracking configurada para a cor desejada.
    private static final int TARGET_PIPELINE_INDEX = 0;

    // Ajustes conservadores para aproximacao; area e percentual da imagem (0-100).
    private static final double TURN_GAIN = 0.025;
    private static final double MAX_TURN = 0.25;
    private static final double APPROACH_POWER = 0.18;
    private static final double STOP_AREA_PERCENT = 8.0;
    private static final long MAX_RESULT_AGE_MS = 250;

    // Campo oficial: 144 x 144 in. O limite de 18 in inclui meia diagonal do
    // envelope expandido permitido (24 x 18 in), tolerancia dimensional e folga.
    private static final double FIELD_SIZE_IN = 144.0;
    private static final double WALL_LIMIT_IN = 18.0;
    // Pose final de estacionamento definida em AutoPrincipal.estacionamento.
    private static final Pose AUTO_PRINCIPAL_END = new Pose(10, 120, 0);

    @Override
    public void runOpMode() {
        Drive drive = new Drive(hardwareMap, telemetry);
        Follower follower = Constants.create(hardwareMap);
        Pose autonomousPose = OpModeStorage.consumeAutonomousPose();
        Pose initialPose = autonomousPose != null ? autonomousPose : AUTO_PRINCIPAL_END;
        follower.setPose(initialPose);
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(TARGET_PIPELINE_INDEX);
        limelight.start();

        try {
            telemetry.addLine("Pronto. Configure a pipeline para a cor alvo e pressione Play.");
            telemetry.addData("Pipeline", TARGET_PIPELINE_INDEX);
            telemetry.addData("Pose inicial", "(%.1f, %.1f, %.1f deg)", initialPose.x(),
                    initialPose.y(), Math.toDegrees(initialPose.heading()));
            telemetry.update();
            waitForStart();

            while (opModeIsActive()) {
                // Atualiza somente a localizacao do Pedro; Drive continua emitindo os comandos.
                follower.localizer.update();
                Pose robotPose = follower.pose();
                LLResult result = limelight.getLatestResult();
                ColorResult target = getLargestFreshColorTarget(result);
                String boundaryStatus = "Dentro da area segura";

                if (target == null) {
                    // Para o robo se a imagem estiver antiga ou se o alvo sumir.
                    drive.run(0, 0, 0, false, 0);
                    telemetry.addData("Alvo", "Sem deteccao valida");
                } else {
                    double txDegrees = target.getTargetXDegrees();
                    double areaPercent = target.getTargetArea();
                    double turn = clamp(txDegrees * TURN_GAIN, -MAX_TURN, MAX_TURN);
                    double forward = areaPercent >= STOP_AREA_PERCENT ? 0 : APPROACH_POWER;

                    if (wouldMoveTowardWall(robotPose, forward)) {
                        forward = 0;
                        boundaryStatus = "Bloqueado: limite da arena";
                    }

                    // tx positivo indica alvo a direita; o giro acompanha esse sinal.
                    drive.run(forward, 0, turn, false, 0);
                    telemetry.addData("Alvo", "Detectado pela pipeline de cor");
                    telemetry.addData("Erro horizontal (graus)", "%.2f", txDegrees);
                    telemetry.addData("Area (%% da imagem)", "%.2f", areaPercent);
                    telemetry.addData("Movimento", forward == 0 ? "Alvo proximo: parado" : "Aproximando");
                }

                telemetry.addData("Pipeline", TARGET_PIPELINE_INDEX);
                telemetry.addData("Pedro X (in)", "%.1f", robotPose.x());
                telemetry.addData("Pedro Y (in)", "%.1f", robotPose.y());
                telemetry.addData("Limite da arena", boundaryStatus);
                telemetry.update();
                idle();
            }
        } finally {
            drive.run(0, 0, 0, false, 0);
            limelight.stop();
        }
    }

    private static ColorResult getLargestFreshColorTarget(LLResult result) {
        if (result == null || !result.isValid()
                || result.getPipelineIndex() != TARGET_PIPELINE_INDEX
                || result.getStaleness() < 0 || result.getStaleness() > MAX_RESULT_AGE_MS) {
            return null;
        }

        List<ColorResult> colorResults = result.getColorResults();
        if (colorResults == null || colorResults.isEmpty()) return null;

        ColorResult largest = null;
        for (ColorResult candidate : colorResults) {
            if (candidate != null && Double.isFinite(candidate.getTargetArea())
                    && (largest == null || candidate.getTargetArea() > largest.getTargetArea())) {
                largest = candidate;
            }
        }
        return largest;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    /** Bloqueia apenas o avanco que levaria o centro do robo para a borda. */
    private static boolean wouldMoveTowardWall(Pose pose, double forward) {
        if (forward <= 0) return false;
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading())) return true;

        double projectedX = Math.cos(pose.heading()) * forward;
        double projectedY = Math.sin(pose.heading()) * forward;
        double maxSafeCoordinate = FIELD_SIZE_IN - WALL_LIMIT_IN;
        return (pose.x() <= WALL_LIMIT_IN && projectedX < 0)
                || (pose.x() >= maxSafeCoordinate && projectedX > 0)
                || (pose.y() <= WALL_LIMIT_IN && projectedY < 0)
                || (pose.y() >= maxSafeCoordinate && projectedY > 0);
    }
}
