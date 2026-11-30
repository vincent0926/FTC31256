package org.firstinspires.ftc.teamcode.superstructure;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.localization.PoseEstimator;
import org.firstinspires.ftc.teamcode.shooting.ShotSolution;
import org.firstinspires.ftc.teamcode.shooting.ShotSolver;
import org.firstinspires.ftc.teamcode.subsystem.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.HoodSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.TurretSubsystem;

/**
 * 唯一同時指揮砲台、仰角、飛輪的地方。
 * IDLE 時：飛輪停、砲台回正中間（0 rad）。
 * AIMING 時：依聯盟選 Constants.Field 的球門座標，用 PoseEstimator 的位姿與速度呼叫 ShotSolver，再下達目標給三個 subsystem。
 * 其他程式（Command）只透過這個類別下指令。
 */
public class Superstructure extends SubsystemBase {

    public enum State {IDLE, AIMING}

    private final Telemetry telemetry;
    private final PoseEstimator poseEstimator;
    private final ShotSolver solver;
    private final TurretSubsystem turret;
    private final HoodSubsystem hood;
    private final FlywheelSubsystem flywheel;

    private State state = State.IDLE;
    private Alliance alliance = Alliance.RED;


    private boolean targetReachable = false;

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

    public void setState(State state) {
        this.state = state;
    }

    public State getState() {
        return state;
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    /**
     * AIMING 中，旋轉、仰角、飛輪都到位、目標在砲台限位內，才為 true。
     * Constants.Shooter.BLOCK_ON_STALE_POSE（位姿太久沒被視覺修正就擋）還沒實作，M5 視覺時再加。
     */
    public boolean readyToShoot() {
        return state == State.AIMING
                && targetReachable
                && turret.atTarget()
                && hood.atTarget()
                && flywheel.atSpeed();
    }

    @Override
    public void periodic() {
        if (state == State.IDLE) {
            flywheel.stop();
            turret.setTargetRad(0, 0);
            targetReachable = false;
            return;
        }

        double goalX = (alliance == Alliance.RED) ? Constants.Field.RED_GOAL_X : Constants.Field.BLUE_GOAL_X;
        double goalY = (alliance == Alliance.RED) ? Constants.Field.RED_GOAL_Y : Constants.Field.BLUE_GOAL_Y;

        // 每圈都重算一次：車子在動、位姿在變，瞄準點要跟著更新（這就是邊走邊射的關鍵）。
        // 位姿和速度都來自 PoseEstimator（Pedro 里程計＋視覺修正），而且是場地座標，跟球門座標同一套
        ShotSolution s = solver.solve(
                poseEstimator.getPose(),
                poseEstimator.getVxInPerSec(),
                poseEstimator.getVyInPerSec(),
                poseEstimator.getOmegaRadPerSec(),
                goalX, goalY);

        // 先記下「夾限之前」的角度能不能到；setTargetRad 會把超出的角度夾在邊界，
        // 夾過之後砲台看起來「到位」了，但其實沒對準，所以要另外記，readyToShoot 才不會誤放行
        targetReachable = turret.isTargetReachable(s.turretAngleRad);
        turret.setTargetRad(s.turretAngleRad, s.turretFeedforwardRadPerSec);
        hood.setAngleDeg(s.hoodDeg);
        flywheel.setTargetRps(s.rps);

        telemetry.addData("aim dist in", s.distanceIn);
        telemetry.addData("aim reachable", targetReachable);
    }
}
