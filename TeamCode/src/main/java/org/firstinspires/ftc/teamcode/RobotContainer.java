package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.command.AimCommand;
import org.firstinspires.ftc.teamcode.command.ArmCommand;
import org.firstinspires.ftc.teamcode.command.DriveCommand;
import org.firstinspires.ftc.teamcode.command.ShootCommand;
import org.firstinspires.ftc.teamcode.localization.Pose2d;
import org.firstinspires.ftc.teamcode.localization.PoseEstimator;
import org.firstinspires.ftc.teamcode.localization.PoseStorage;
import org.firstinspires.ftc.teamcode.shooting.ShotSolver;
import org.firstinspires.ftc.teamcode.shooting.ShotTable;
import org.firstinspires.ftc.teamcode.subsystem.ArmSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.OrbitSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.HoodSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.VisionSubsystem;
import org.firstinspires.ftc.teamcode.superstructure.Alliance;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;

/**
 * 建立所有物件並綁定按鍵。OpMode 只要 new 一個 RobotContainer。
 * SubsystemBase 建構時會自動註冊到 CommandScheduler，不需要再呼叫 register()。
 * 建立順序 = periodic() 執行順序：Vision → PoseEstimator → 其他 → Superstructure。
 *
 * 駕駛（gamepad1）
 *   左搖桿        前後、平移
 *   右搖桿 X      旋轉
 *   Start        目前車頭方向設為駕駛的前方（只記偏移量，不重設 IMU）
 *   右肩鍵（按住） 慢速模式
 *   左肩鍵（按住） 吸取
 *   B（按住）     吸取反轉吐球
 *
 * 操作手（gamepad2）
 *   Y            瞄準開／關（砲台、仰角、飛輪自動依位姿動作）
 *   A（按住）     發射（全部到位才送球）
 *   Back         切換聯盟（紅／藍）
 */
public class RobotContainer {

    public final VisionSubsystem vision;
    public final PoseEstimator poseEstimator;
    public final DriveSubsystem drive;
    public final IntakeSubsystem intake;
    public final OrbitSubsystem feeder;
    public final TurretSubsystem turret;
    public final HoodSubsystem hood;
    public final FlywheelSubsystem flywheel;
    public final Superstructure superstructure;
    public final ArmSubsystem arm;
    private final GamepadEx driver;
    private final GamepadEx operator;

    /** TeleOp 用：綁定搖桿預設指令與按鍵，並接手自動結束的位姿（PoseStorage） */
    public RobotContainer(HardwareMap hardwareMap, Telemetry telemetry,
                          Gamepad gamepad1, Gamepad gamepad2) {
        this(hardwareMap, telemetry, gamepad1, gamepad2, true);
    }

    /**
     * @param bindControls true = TeleOp：綁搖桿與按鍵，並從 PoseStorage 接手自動結束的位姿。
     *                     false = 自動路線用：不綁搖桿預設指令、不綁按鍵，
     *                     底盤只聽 FollowPathCommand，避免手把誤觸或 manual(0,0,0) 蓋掉路徑
     */
    public RobotContainer(HardwareMap hardwareMap, Telemetry telemetry,
                          Gamepad gamepad1, Gamepad gamepad2, boolean bindControls) {
        // Limelight 還沒在 Driver Hub 設定，先不建（hardwareMap.get 找不到會在 INIT 當掉）。
        // PoseEstimator、PathOnlyAuto 都能處理 null。設定好之後改回：
        // vision = new VisionSubsystem(hardwareMap, telemetry);
        vision       = null;
        poseEstimator = new PoseEstimator(hardwareMap, telemetry, vision);

        // TeleOp 緊接在自動之後：接手自動結束的位姿（取一次就清空）。
        // 要在建 DriveSubsystem 之前設，駕駛的「前方」才會是 TeleOp 開始時的車頭方向
        if (bindControls) {
            Pose2d handoff = PoseStorage.take();
            if (handoff != null) poseEstimator.setPose(handoff);
        }

        drive    = new DriveSubsystem(poseEstimator, telemetry);   // 透過 Pedro Follower 開車
        intake   = new IntakeSubsystem(hardwareMap, telemetry);
        feeder   = new OrbitSubsystem(hardwareMap, telemetry);
        turret   = new TurretSubsystem(hardwareMap, telemetry);
        hood     = new HoodSubsystem(hardwareMap, telemetry);
        flywheel = new FlywheelSubsystem(hardwareMap, telemetry);
        arm = new ArmSubsystem(hardwareMap, telemetry);

        ShotTable table = new ShotTable(
                Constants.Shooter.TABLE_DIST_IN,
                Constants.Shooter.TABLE_HOOD_DEG,
                Constants.Shooter.TABLE_RPS,
                Constants.Shooter.TABLE_TOF_SEC);
        ShotSolver solver = new ShotSolver(table, Constants.Shooter.SOLVER_ITERATIONS);

        superstructure = new Superstructure(
                poseEstimator, solver, turret, hood, flywheel, telemetry);

        driver   = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);

        if (bindControls) {
            configureDefaultCommands();
            configureButtonBindings();
        }
    }

    private void configureDefaultCommands() {
        drive.setDefaultCommand(new DriveCommand(
                drive,
                driver::getLeftX,          // 平移 strafe
                () -> -driver.getLeftY(),  // 前後 forward（搖桿往前是負值，所以加負號）
                driver::getRightX));       // 旋轉 turn
    }

    private void configureButtonBindings() {
        // ---- 駕駛 ----
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
              .whenPressed(new InstantCommand(() -> drive.setSpeedScale(Constants.Drive.SLOW_SCALE)))
              .whenReleased(new InstantCommand(() -> drive.setSpeedScale(1.0)));

        driver.getGamepadButton(GamepadKeys.Button.START)
              .whenPressed(new InstantCommand(drive::resetHeading));

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
              .whenHeld(new StartEndCommand(intake::in, intake::stop, intake));

        driver.getGamepadButton(GamepadKeys.Button.B)
              .whenHeld(new StartEndCommand(intake::out, intake::stop, intake));

        driver.getGamepadButton(GamepadKeys.Button.Y)
                .whenPressed(new ArmCommand(arm, 90));
        driver.getGamepadButton(GamepadKeys.Button.X)
                .whenPressed(new ArmCommand(arm, 0));

        // ---- 操作手 ----
        operator.getGamepadButton(GamepadKeys.Button.Y)
                .toggleWhenPressed(new AimCommand(superstructure));

        operator.getGamepadButton(GamepadKeys.Button.A)
                .whenHeld(new ShootCommand(superstructure, feeder));

        operator.getGamepadButton(GamepadKeys.Button.BACK)
                .whenPressed(new InstantCommand(() -> superstructure.setAlliance(
                        superstructure.getAlliance() == Alliance.RED ? Alliance.BLUE : Alliance.RED)));
    }
}
