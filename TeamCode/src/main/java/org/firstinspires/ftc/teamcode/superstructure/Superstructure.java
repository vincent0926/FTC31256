package org.firstinspires.ftc.teamcode.superstructure;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.localization.PoseEstimator;
import org.firstinspires.ftc.teamcode.shooting.ShotSolver;
import org.firstinspires.ftc.teamcode.subsystem.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.HoodSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.TurretSubsystem;

/**
 * 唯一同時指揮砲台、仰角、飛輪的地方。
 * AIMING 時：用 PoseEstimator 的位姿與速度呼叫 ShotSolver，再下達目標給三個 subsystem。
 * 其他程式（Command）只透過這個類別下指令。
 */
public class Superstructure extends SubsystemBase {

    public enum State { IDLE, AIMING }

    private final Telemetry telemetry;
    private final PoseEstimator poseEstimator;
    private final ShotSolver solver;
    private final TurretSubsystem turret;
    private final HoodSubsystem hood;
    private final FlywheelSubsystem flywheel;

    private State state = State.IDLE;
    private Alliance alliance = Alliance.RED;

    public Superstructure(PoseEstimator poseEstimator, ShotSolver solver,
                          TurretSubsystem turret, HoodSubsystem hood,
                          FlywheelSubsystem flywheel, Telemetry telemetry) {
        this.poseEstimator = poseEstimator;
        this.solver = solver;
        this.turret = turret;
        this.hood = hood;
        this.flywheel = flywheel;
        this.telemetry = telemetry;
    }

    public void setState(State state) { this.state = state; }
    public State getState() { return state; }

    public void setAlliance(Alliance alliance) { this.alliance = alliance; }
    public Alliance getAlliance() { return alliance; }

    /**
     * AIMING 中，旋轉、仰角、飛輪都到位、目標在砲台限位內，才為 true。
     * 若 Constants.Shooter.BLOCK_ON_STALE_POSE 為 true，位姿太久沒修正也要擋。
     */
    public boolean readyToShoot() {
        // TODO
        return false;
    }

    @Override
    public void periodic() {
        // TODO: IDLE 不動作；AIMING 依 alliance 選目標座標 → solver.solve → 下達三個目標
    }
}
