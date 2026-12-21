package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerCollect.FlowerCollect;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelAdvanced.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Trigger.Trigger;

import java.util.Arrays;
import java.util.concurrent.TimeUnit;

@Autonomous(name = "autonomoJoão", group = "Autonomous")
public class autonomoJoão extends LinearOpMode {
    private static final double RPM = 2500;
    private static final long TEMPO_LANCAMENTO_MS = 1750;
    private enum Phase {
        WARMING, SHOOTING, FOLLOWING, OPENING_FLOWER, COLLECTING_FLOWER,
        CLOSING_FLOWER, DONE
    }
    private static final int SHOT_JARDIM = 3;
    private static final int SHOT_ESTACIONAMENTO = 5;
    private static final int PREP_FLOWER = 6;
    private static final int COLLECT_FLOWER = 7;
    private static final int SHOT_FLOWER = 8;
    private static final String[] PATH_NAMES = {
            "avanco", "preparacao jardim", "coleta jardim", "lancamento jardim",
            "coleta estacionamento", "lancamento estacionamento", "preparacao flower",
            "coleta flower", "lancamento flower", "estacionar"
    };
    private Phase phase;
    private Path[] paths;
    private int pathIndex = -1;
    private int groupStart;
    private int groupEnd;
    private int shotNumber;
    private long phaseStartedNanos;
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(56, 8, 90);
    private final Pose tiroInicial = poses.of(56, 20, 180);
    private final Pose preparaJardim = poses.of(36.4144, 12, 180);
    private final Pose jardim = poses.of(11.0366, 12, 180);
    private final Pose tiroJardim = poses.of(25, 130.37, 310);
    private final Pose estacionamento = poses.of(12.5727, 106.6135, 180);
    private final Pose controleColeta = poses.of(46.8549, 104.3021, 0);
    private final Pose controleRetorno = poses.of(45.6637, 104.3294, 0);
    private final Pose tiroEstacionamento = poses.of(25, 130.37, 310);
    private final Pose preparaFlower = poses.of(47.3378, 118.6566, 90);
    private final Pose flowerPose = poses.of(47.8111, 129 ,90);
    private final Pose controleFlower = poses.of(47.785, 102.5212, 0);
    private final Pose tiroFlower = poses.of(25, 130.37, 310);
    private final Pose vaga = poses.of(11.4166, 116.5233, 0);

    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Trigger trigger;
    private Flywheel flywheel;
    private FlowerCollect flower;

    @Override
    public void runOpMode() {
        OpModeStorage.clearAutonomousPose();
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap, telemetry);
        transfer = new Transfer(hardwareMap, telemetry);
        trigger = new Trigger(hardwareMap, telemetry);
        flywheel = new Flywheel(hardwareMap, telemetry);
        flower = new FlowerCollect(hardwareMap, telemetry, true);
        boolean started = false;
        try {
            shooting(false);
            intake.offMotor();
            flower.setClosed();
            follower.setPose(start);
            follower.holdEnd.set(true);
            waitForStart();
            if (isStopRequested()) return;
            started = true;
            intake.onMotor();
            flywheel.applyRpm(RPM);
            follower.hold(start);
            startAutonomous();
            while (opModeIsActive()) {
                updateAutonomous();
                telemetry.addData("Fase", phase);
                telemetry.addData("Trajeto", pathIndex < 0 ? "inicio" : PATH_NAMES[pathIndex]);
                telemetry.addData("Lancamento", shotNumber);
                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("RPM", flywheel.getRPM());
                telemetry.update();
                idle();
            }
        } finally {
            shooting(false);
            intake.offMotor();
            flywheel.stopMotors();
            flower.setClosed();
            if (started) {
                follower.localizer.update();
                OpModeStorage.saveAutonomousPose(follower.pose());
            }
            follower.stop();
            follower.drivetrain.stop();
        }
    }

    private void shooting(boolean on) {
        trigger.run(on);
        transfer.run(on);
    }

    private void startAutonomous() {
        paths = new Path[] {preparacaoLancamento(), preparacaoJardim(), coletaJardim(),
                lancamentoJardim(), coletaEstacionamento(), lancamentoEstacionamento(),
                preparacaoFlower(), coletaFlower(), lancamentoFlower(), estacionar()};
        pathIndex = -1;
        shotNumber = 0;
        phase = Phase.WARMING;
        phaseStartedNanos = System.nanoTime();
    }

    private void updateAutonomous() {
        long now = System.nanoTime();
        long elapsed = TimeUnit.NANOSECONDS.toMillis(now - phaseStartedNanos);
        if (phase != Phase.DONE) flywheel.applyRpm(RPM);
        follower.update();

        switch (phase) {
            case WARMING:
                if (elapsed >= AutonomousConstants.SPIN_UP_MS) beginShot(now);
                break;
            case SHOOTING:
                if (elapsed >= TEMPO_LANCAMENTO_MS) {
                    shooting(false);
                    advancePath(now);
                }
                break;
            case FOLLOWING:
                pathIndex = follower.following()
                        ? Math.min(groupEnd, groupStart + follower.pathIndex()) : groupEnd;
                if (!follower.following() && !follower.isBusy()) {
                    if (pathIndex == SHOT_JARDIM || pathIndex == SHOT_ESTACIONAMENTO
                            || pathIndex == SHOT_FLOWER) {
                        beginShot(now);
                    } else if (pathIndex == COLLECT_FLOWER) {
                        enterPhase(Phase.COLLECTING_FLOWER, now);
                    } else {
                        advancePath(now);
                    }
                }
                break;
            case OPENING_FLOWER:
                if (elapsed >= AutonomousConstants.FLOWER_SERVO_SETTLE_MS) advancePath(now);
                break;
            case COLLECTING_FLOWER:
                if (elapsed >= AutonomousConstants.FLOWER_COLLECT_MS) {
                    flower.setClosed();
                    enterPhase(Phase.CLOSING_FLOWER, now);
                }
                break;
            case CLOSING_FLOWER:
                if (elapsed >= AutonomousConstants.FLOWER_SERVO_SETTLE_MS) advancePath(now);
                break;
            case DONE:
                shooting(false);
                intake.offMotor();
                flywheel.stopMotors();
                break;
        }
    }

    private void enterPhase(Phase next, long now) {
        phase = next;
        phaseStartedNanos = now;
    }

    private void beginShot(long now) {
        shotNumber++;
        shooting(true);
        enterPhase(Phase.SHOOTING, now);
    }

    private void advancePath(long now) {
        int next = pathIndex + 1;
        if (next >= paths.length) {
            intake.offMotor();
            flywheel.stopMotors();
            enterPhase(Phase.DONE, now);
            return;
        }
        if (next == PREP_FLOWER && phase != Phase.OPENING_FLOWER
                && phase != Phase.CLOSING_FLOWER) {
            flower.setOpen();
            enterPhase(Phase.OPENING_FLOWER, now);
            return;
        }
        groupStart = next;
        groupEnd = next;
        while (groupEnd < paths.length - 1 && groupEnd != SHOT_JARDIM
                && groupEnd != SHOT_ESTACIONAMENTO && groupEnd != COLLECT_FLOWER
                && groupEnd != SHOT_FLOWER) {
            groupEnd++;
        }
        pathIndex = next;
        follower.follow(Paths.path(Arrays.copyOfRange(paths, groupStart, groupEnd + 1)));
        enterPhase(Phase.FOLLOWING, now);
    }

    private Path preparacaoLancamento() {
        return Paths.line(start, tiroInicial).linear(start, tiroInicial);
    }

    private Path preparacaoJardim() {
        return Paths.line(tiroInicial, preparaJardim).linear(tiroInicial, preparaJardim);
    }

    private Path coletaJardim() {
        return Paths.line(preparaJardim, jardim).constant(jardim);
    }

    private Path lancamentoJardim() {
        return Paths.line(jardim, tiroJardim).linear(jardim, tiroJardim);
    }

    private Path coletaEstacionamento() {
        return Paths.curve(tiroJardim, controleColeta, estacionamento)
                .linear(tiroJardim, estacionamento);
    }

    private Path lancamentoEstacionamento() {
        return Paths.curve(estacionamento, controleRetorno, tiroEstacionamento)
                .linear(estacionamento, tiroEstacionamento);
    }

    private Path preparacaoFlower() {
        return Paths.line(tiroEstacionamento, preparaFlower).linear(tiroEstacionamento, preparaFlower);
    }

    private Path coletaFlower() {
        return Paths.line(preparaFlower, flowerPose).constant(flowerPose);
    }

    private Path lancamentoFlower() {
        return Paths.curve(flowerPose, controleFlower, tiroFlower).linear(flowerPose, tiroFlower);
    }

    private Path estacionar() {
        return Paths.line(tiroFlower, vaga).linear(tiroFlower, vaga);
    }
}
