# 分層架構重構 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把 TeamCode 重構成「Subsystems → PoseEstimator／ShotSolver → Superstructure → RobotContainer」，支援移動中射擊與 AprilTag 位姿修正。

**Architecture:** 純計算類別（`ShotSolver`、`ShotTable`、`PoseHistory`、`PoseCorrector`、`VisionGate`、`LoopTimer`）不依賴 FTC SDK，用 JUnit 在電腦上測試。硬體類別（Flywheel、Hood、Turret、Intake、Feeder、Vision、PoseEstimator）只做執行與搬運資料。`Superstructure` 是唯一同時指揮多個 subsystem 的地方。

**Tech Stack:** Java 8、SolversLib 0.3.6、Pedro Pathing（兩輪 localizer）、FTC SDK VisionPortal／AprilTagProcessor、JUnit 4.13.2（`TeamCode/build.gradle` 已有 `testImplementation`）。

**Spec:** `docs/superpowers/specs/2026-11-28-layered-architecture-design.md`

## Global Constraints

- 專案根目錄（以下路徑都相對於它）：`FtcRobotController-master/FtcRobotController-master/`；程式在 `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`，測試在 `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/`。
- 套件與資料夾名稱一律小寫：`subsystem`、`command`、`superstructure`、`localization`、`shooting`、`util`。
- 單位：位置為英吋、角度為弧度（與 Pedro 一致）；馬達／伺服對外介面沿用現有的度與 RPS。
- 純計算類別禁止 import `com.qualcomm`、`org.firstinspires.ftc.robotcore`、`com.pedropathing`、`com.seattlesolvers`。
- 主迴圈不得等待視覺、不得 `sleep`。
- 位姿只由 `PoseEstimator` 對外提供；`Follower.update()` 只在 `PoseEstimator.periodic()` 呼叫一次。
- 此資料夾**不是 git 倉庫**，所以計畫中沒有 commit 步驟；每個 Task 結尾的 Checkpoint 取代它。
- 所有標「需實測」的數字都是占位值，不得當成已驗證。
- 驗證指令（在專案根目錄）：單元測試 `gradlew.bat :TeamCode:testDebugUnitTest`；編譯 `gradlew.bat :TeamCode:compileDebugJavaWithJavac`。若這台電腦沒有 Android SDK 而無法執行，改用 Android Studio 的 Build > Make Project，並在回報中註明。

## Review Focus

1. 視覺量測的時間戳比歷史緩衝最舊的樣本還早：丟棄，不得套用到目前位姿（Task 4 測試）。
2. 航向在 ±180° 附近：歷史插值與修正量都不能繞一圈（Task 4 測試）。
3. 砲台目標超出限位：夾在限位內且 `readyToShoot` 為 false，不得穿越線材限位（Task 2 的 `clamp` 測試、Task 7 的 `isTargetReachable`、Task 8 的 `readyToShoot`）。
4. 機器人剛好在目標點上（距離 0）或查表距離超出範圍：不得出現 NaN，查表夾在端點（Task 2、3 測試）。
5. 鏡頭無偵測、被拔掉或回傳空結果：`Vision` 回傳「無量測」，`PoseEstimator` 繼續只用里程計，不丟例外（Task 6 Step 2 的要求，無自動測試，上機時拔掉鏡頭驗證）。
6. `DriveSubsystem.resetHeading()` 不可重設 IMU，否則 Pedro 的航向會瞬間跳掉（Task 5）。

---

### Task 1: 恢復可編譯的基底、套件改小寫、補齊 Intake／Flywheel／Hood

目前 `RobotContainer` 與 `ShootCommand` 參照了不存在的 `IntakeSubsystem`、`ShooterSubsystem`，專案現在無法編譯。

**Files:**
- 備份：把整個 `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` 複製到 `TeamCode/_backup_before_refactor/`（完成全部 Task 並確認後再刪）
- 改名：`Subsystem/` → `subsystem/`，`Commands/` → `command/`（Windows 大小寫相同，先改成暫名 `tmp_x` 再改成目標名），並更新所有 `package` 與 `import`
- Create: `subsystem/IntakeSubsystem.java`、`subsystem/FlywheelSubsystem.java`、`subsystem/HoodSubsystem.java`
- Delete: `command/ShootCommand.java` 舊內容改寫（見 Interfaces）
- Modify: `Constants.java`、`RobotContainer.java`

**Interfaces:**
- Produces:
  - `IntakeSubsystem(HardwareMap, Telemetry)`；`void in()`、`void out()`、`void stop()`（功率取 `Constants.Intake`）
  - `FlywheelSubsystem(HardwareMap, Telemetry)`；`void setTargetRps(double)`、`void stop()`、`double getRps()`、`boolean atSpeed()`（誤差在 `Constants.Flywheel.RPS_TOLERANCE` 內）。使用 `Motor.RunMode.VelocityControl` 內建速度模式，`TICKS_PER_REV` 換算 RPS
  - `HoodSubsystem(HardwareMap, Telemetry)`；`void setAngleDeg(double)`（夾在 `MIN_DEG`～`MAX_DEG`）、`double getTargetDeg()`、`boolean atTarget()`（伺服無回授，回傳「已送出且經過 `SETTLE_MS` 毫秒」）
- `Constants` 新增巢狀類別：
  - `Flywheel`：把現有 `Shooter` 的 `FLYWHEEL`、`FLYWHEEL_INVERTED`、`TICKS_PER_REV`、`RPS_TOLERANCE` 搬入
  - `Hood`：`SERVO = "compression"`、`MIN_DEG = 0`、`MAX_DEG = 180`、`START_DEG = 90`、`SETTLE_MS = 300`（**我的假設：現有 compression 伺服就是仰角機構，需使用者確認**）
  - 移除 `Constants.Shooter`

- [ ] **Step 1:** 備份，然後完成套件改名並全專案替換 `package`／`import`，確認沒有舊大寫套件殘留（搜尋 `teamcode.Subsystem`、`teamcode.Commands` 應為 0 筆）。
- [ ] **Step 2:** 實作 `IntakeSubsystem`（與現有 `FeederSubsystem` 同風格：`Motor`、`RawPower`、`BRAKE`）。
- [ ] **Step 3:** 實作 `FlywheelSubsystem`、`HoodSubsystem`，並更新 `Constants`。
- [ ] **Step 4:** 暫時把 `RobotContainer` 的 `ShooterSubsystem` 換成 `FlywheelSubsystem`＋`HoodSubsystem`；按鍵：`Y` toggle 飛輪（`setTargetRps(Constants.Flywheel.TARGET_RPS)`，占位 50）、方向鍵上下調 `HoodSubsystem`（每次 5°）；`ShootCommand(FlywheelSubsystem, FeederSubsystem)` 保持「達速才送球」行為。
- [ ] **Step 5: Checkpoint** — 執行編譯指令，預期成功；`MecanumTeleOp` 行為與舊版相同（開車、吸球、發射）。

---

### Task 2: ShotTable 與 AngleMath（純計算）

**Files:**
- Create: `shooting/ShotParams.java`、`shooting/ShotTable.java`、`shooting/AngleMath.java`
- Test: `shooting/ShotTableTest.java`、`shooting/AngleMathTest.java`

**Interfaces:**
- Produces:
  - `ShotParams`：不可變，欄位 `final double hoodDeg, rps, timeOfFlightSec`
  - `ShotTable(double[] distanceIn, double[] hoodDeg, double[] rps, double[] timeOfFlightSec)`：長度需一致且至少 2 筆、距離嚴格遞增，否則 `IllegalArgumentException`
  - `ShotParams lookup(double distanceIn)`：線性插值，超出範圍夾在端點
  - `AngleMath.normalize(double rad)` → (-π, π]；`AngleMath.clamp(double v, double min, double max)`；`AngleMath.angleDiff(double a, double b)` = normalize(a−b)

- [ ] **Step 1: 寫測試** `ShotTableTest`：表 `{40,80}` 英吋 → hood `{20,40}`、rps `{40,60}`、tof `{0.5,1.0}`。
  - `lookup(60)` → hood 30、rps 50、tof 0.75（容差 1e-9）
  - `lookup(10)` 等於 `lookup(40)`；`lookup(200)` 等於 `lookup(80)`
  - 單筆資料、距離未遞增、陣列長度不同 → 皆拋 `IllegalArgumentException`
  - `AngleMathTest`：`normalize(3π)` 約 π（結果在 (-π,π]）、`normalize(-π)` 約 π 或 -π 皆可但必須落在區間內、`angleDiff(-3.0, 3.0)` 約 0.2832（不是 −6）、`clamp(5, -1, 1)` = 1。
- [ ] **Step 2:** 執行 `gradlew.bat :TeamCode:testDebugUnitTest --tests "*ShotTableTest" --tests "*AngleMathTest"`，預期失敗（類別不存在）。
- [ ] **Step 3:** 實作上述三個類別。
- [ ] **Step 4:** 同一指令，預期全部通過。
- [ ] **Step 5: Checkpoint** — 在 `Constants.java` 新增 `Shooter` 巢狀類別的占位查表：`TABLE_DIST_IN = {30, 60, 90, 120}`、`TABLE_HOOD_DEG = {30, 45, 60, 70}`、`TABLE_RPS = {40, 50, 60, 70}`、`TABLE_TOF_SEC = {0.4, 0.55, 0.7, 0.85}`，註解標「占位，需實測」。

---

### Task 3: ShotSolver（純計算）

**Files:**
- Create: `localization/Pose2d.java`、`shooting/ShotSolution.java`、`shooting/ShotSolver.java`
- Test: `shooting/ShotSolverTest.java`

**Interfaces:**
- Consumes: Task 2 的 `ShotTable`、`ShotParams`、`AngleMath`
- Produces:
  - `Pose2d`：不可變，`final double x, y, heading`（英吋、弧度）
  - `ShotSolution`：`final double turretAngleRad`（相對車頭，已 normalize）、`turretFeedforwardRadPerSec`、`hoodDeg`、`rps`、`distanceIn`、`timeOfFlightSec`
  - `ShotSolver(ShotTable table, int iterations)`；`ShotSolution solve(Pose2d robot, double vxInPerSec, double vyInPerSec, double omegaRadPerSec, double goalX, double goalY)`

- [ ] **Step 1: 寫測試** `ShotSolverTest`，使用常數 tof 1.0 s、rps 50、hood 45 的兩點表（距離 `{0,200}`），`iterations = 3`：
  - `stationary_aimsAtGoal`：機器人 (0,0) 朝 0，目標 (100,0)，速度 0 → `turretAngleRad` = 0、`distanceIn` = 100
  - `headingSubtracted`：機器人朝 π/2、目標 (100,0) → `turretAngleRad` ≈ −π/2（容差 1e-9）
  - `movingRobot_leadsTarget`：機器人 (0,0) 朝 0、速度 (0,10)，目標 (100,0) → `turretAngleRad` ≈ `atan2(-10, 100)`、`distanceIn` ≈ `sqrt(100²+10²)`（容差 1e-6）
  - `feedforwardCountersRotation`：`omega = 0.5` → `turretFeedforwardRadPerSec` = −0.5
  - `goalOnRobot_noNaN`：機器人與目標同一點 → 所有輸出為有限數
- [ ] **Step 2:** 執行 `--tests "*ShotSolverTest"`，預期失敗。
- [ ] **Step 3:** 實作 `solve`：迭代 `iterations` 次——以目前距離查 tof，虛擬目標 = 真實目標 − 速度 × tof，再重新算距離；最後用虛擬目標算 `turretAngleRad = normalize(atan2(dy, dx) − heading)`；hood、rps 取最終距離的查表值。
- [ ] **Step 4:** 預期通過。
- [ ] **Step 5: Checkpoint** — 全部純計算測試一起跑（`gradlew.bat :TeamCode:testDebugUnitTest`），預期全綠。

---

### Task 4: PoseHistory、PoseCorrector、VisionGate（純計算）

**Files:**
- Create: `localization/PoseHistory.java`、`localization/PoseCorrector.java`、`localization/VisionMeasurement.java`、`localization/VisionGate.java`
- Test: `localization/PoseHistoryTest.java`、`localization/PoseCorrectorTest.java`、`localization/VisionGateTest.java`

**Interfaces:**
- Consumes: `Pose2d`、`AngleMath`
- Produces:
  - `PoseHistory(int capacity)`；`void add(long tNanos, Pose2d pose)`；`Pose2d at(long tNanos)`：兩樣本間線性插值（航向用 `angleDiff` 插值）；早於最舊樣本回傳 `null`；晚於最新樣本回傳最新樣本
  - `PoseCorrector.correct(Pose2d current, Pose2d historicalAtFrame, Pose2d measured, double posGain, double headingGain)` → `Pose2d`：新位姿 = current + gain × (measured − historical)，航向差用 `angleDiff`
  - `VisionMeasurement`：`final Pose2d pose; final long frameNanos; final int tagCount; final double minDecisionMargin; final double avgDistanceIn`
  - `VisionGate(double maxSpeedInPerSec, double maxOmegaRadPerSec, int minTags, double minDecisionMargin, double maxDistanceIn)`；`boolean accept(VisionMeasurement m, double speedInPerSec, double omegaRadPerSec)`

- [ ] **Step 1: 寫測試**
  - `PoseHistoryTest`：加入 t=0 的 (0,0,0) 與 t=1e9 的 (10,20,0) → `at(5e8)` 為 (5,10,0)；`at(-1)` 為 null；`at(2e9)` 為 (10,20,0)；容量 2 時加第 3 筆後，最舊樣本被丟，`at` 該時間回傳 null；航向 179° 與 −179° 之間 `at` 中點的航向，`abs` 約 π（不是 0）
  - `PoseCorrectorTest`：current (10,10,0)、historical (0,0,0)、measured (2,−4,0)；gain 1 → (12,6,0)；gain 0 → (10,10,0)；gain 0.5 → (11,8,0)。航向：historical 179°、measured −179°、headingGain 1、current 航向 0 → 結果航向約 +2°（弧度 0.0349），不是 −358°
  - `VisionGateTest`（門檻 速度 20、角速度 1.0、至少 1 個 tag、決策分數 30、距離 100）：全部合格 → true；速度 25 → false；角速度 1.5 → false；0 個 tag → false；分數 20 → false；距離 120 → false
- [ ] **Step 2:** 執行這三個測試類別，預期失敗。
- [ ] **Step 3:** 實作四個類別（`PoseHistory` 用環形陣列，不配置新物件於每次 `add` 之外）。
- [ ] **Step 4:** 預期通過。
- [ ] **Step 5: Checkpoint** — 在 `Constants.java` 新增 `Vision` 巢狀類別（占位，需實測）：`CAMERA_NAME = "Webcam 1"`、`WIDTH = 640`、`HEIGHT = 480`、`MAX_SPEED_IN_S = 20`、`MAX_OMEGA_RAD_S = 1.0`、`MIN_TAGS = 1`、`MIN_DECISION_MARGIN = 30`、`MAX_DISTANCE_IN = 100`、`POSITION_GAIN = 0.2`、`HEADING_GAIN = 0.05`、`HISTORY_CAPACITY = 100`，以及鏡頭相對機器人中心的位置與姿態（x、y、z 英吋，yaw、pitch、roll 度）全部設 0 並標「需實測」。

---

### Task 5: Pedro 設定、PoseEstimator，並修正 DriveSubsystem 的航向歸零

**Files:**
- Modify: `pedro/Constants.java`（補完 `create(HardwareMap)`）、`subsystem/DriveSubsystem.java`、`Constants.java`
- Create: `localization/PoseEstimator.java`

**Interfaces:**
- Consumes: Task 4 的 `PoseHistory`、`PoseCorrector`、`VisionGate`、`VisionMeasurement`、`Pose2d`
- Produces:
  - `pedro.Constants.create(HardwareMap)` 回傳 `Follower`：兩輪 localizer（兩顆里程計＋ `imu`）、麥克納姆底盤；編碼器名稱、輪子偏移、ticks→英吋、馬達名稱沿用 `Constants.Drive` 並以 `TwoWheelTuner` 對照取得 API 與欄位名稱；數值全部為占位並標「需實測」
  - `PoseEstimator(HardwareMap, Telemetry, VisionSource vision)`，其中 `interface VisionSource { VisionMeasurement pollLatest(); }`（回傳 null 代表沒有新量測，且同一筆不重複回傳）
  - `Pose2d getPose()`、`double getSpeedInPerSec()`、`double getVxInPerSec()`、`double getVyInPerSec()`、`double getOmegaRadPerSec()`、`void setPose(Pose2d)`、`double secondsSinceCorrection()`
  - `DriveSubsystem.getHeadingDeg()` 行為不變（IMU yaw 扣掉偏移量）；`resetHeading()` 改為「記下目前 yaw 當偏移量」，不再呼叫 `imu.resetYaw()`

- [ ] **Step 1:** 先用 `javap` 對照實際 Pedro 版本確認 `Follower`、`Pose`、座標系轉換類別的方法名稱（`getPose`、`setPose`、`getVelocity`、`getAngularVelocity`、`update`、FTC 座標轉 Pedro 座標的轉換方法），把結果寫在 `PoseEstimator` 檔頭註解；不要憑記憶寫 API。
- [ ] **Step 2:** 補完 `pedro/Constants.create`，確認 `Tuning`、各 `*Tuner` 仍能編譯。
- [ ] **Step 3:** 實作 `PoseEstimator`（`SubsystemBase`）：`periodic()` 依序做 (a) `follower.update()` (b) 以 `System.nanoTime()` 把位姿存入 `PoseHistory` (c) `vision.pollLatest()` 非 null 時，先用 `VisionGate.accept`，通過則用 `PoseHistory.at(frameNanos)`；結果為 null 就丟棄；否則 `PoseCorrector.correct` 並 `follower.setPose(...)`，記下修正時間 (d) 輸出位姿與修正年齡到 telemetry。視覺量測的座標必須已是 Pedro 座標（由 Task 6 的 `Vision` 負責轉換）。
- [ ] **Step 4:** 修改 `DriveSubsystem` 的航向偏移，並確認建構函式裡的 `imu.resetYaw()` 只出現在建構時（早於 Pedro 初始化）。
- [ ] **Step 5: Checkpoint** — 編譯成功。上機項目（交給使用者）：不接視覺，推車一圈再回原點，確認 telemetry 位姿回到接近起點；按 Start 歸零航向，確認位姿航向**不跳動**。

---

### Task 6: VisionSubsystem（AprilTag，不阻塞）

**Files:**
- Create: `subsystem/VisionSubsystem.java`
- Modify: `Constants.java`（若 Task 4 的 `Vision` 常數不足）

**Interfaces:**
- Consumes: `PoseEstimator.VisionSource`、`VisionMeasurement`、`Constants.Vision`
- Produces: `VisionSubsystem(HardwareMap, Telemetry)` implements `PoseEstimator.VisionSource`；`void setEnabled(boolean)`（用 `VisionPortal.setProcessorEnabled` 或串流開關，預設啟用）；`boolean isEnabled()`

- [ ] **Step 1:** 建立 `AprilTagProcessor`（使用當季 tag 函式庫、`setCameraPose` 帶入 `Constants.Vision` 的外參、輸出單位英吋與度），再以 `VisionPortal.Builder` 建立：指定 `Constants.Vision.CAMERA_NAME`、`Size(WIDTH, HEIGHT)`、`StreamFormat.MJPEG`、`enableLiveView(false)`。
- [ ] **Step 2:** `periodic()` 只讀 `processor.getDetections()`（不等待）：取有場地位置資料（`robotPose` 非 null）的偵測，彙整成一筆 `VisionMeasurement`（位姿取各 tag 的平均、`frameNanos` 取 `frameAcquisitionNanoTime`、`tagCount`、最小決策分數、平均距離），並把位姿從 FTC 場地座標轉成 Pedro 座標（使用 Task 5 Step 1 查到的轉換方法）。同一影格不重複回傳。沒有偵測或例外時，保存「無量測」，不拋例外。
- [ ] **Step 3:** 實作 `pollLatest()`：回傳並清空最新一筆。
- [ ] **Step 4: Checkpoint** — 編譯成功。上機項目（交給使用者）：機器人放在已知位置、看著 tag，比較 telemetry 位姿與實際位置；若偏差很大或方向相反，先檢查鏡頭外參與座標轉換，再調增益。

---

### Task 7: TurretSubsystem

**Files:**
- Create: `subsystem/TurretSubsystem.java`
- Modify: `Constants.java`

**Interfaces:**
- Consumes: `AngleMath.clamp`
- Produces: `TurretSubsystem(HardwareMap, Telemetry)`；`void setTargetRad(double rad, double feedforwardRadPerSec)`（目標以 `AngleMath.clamp` 夾在 `MIN_RAD`～`MAX_RAD` 之間）；`double getAngleRad()`；`boolean atTarget()`（誤差在 `TOLERANCE_RAD` 內）；`boolean isTargetReachable(double rad)`（未夾限即在範圍內）；`void stop()`
- `Constants.Turret`：`MOTOR = "turret"`、`INVERTED = false`、`TICKS_PER_REV_OUTPUT`（編碼器 tick 換算到砲台輸出軸一圈，占位 1000）、`MIN_RAD = -π`、`MAX_RAD = π`（**使用者尚不知道實際行程，預設有限位，需實測**）、`TOLERANCE_RAD = Math.toRadians(2)`、`kP`、`kV`（占位）；馬達名稱需與 Robot Configuration 一致，使用者需確認

- [ ] **Step 1:** 用 `Motor.RunMode.PositionControl`（或 SolversLib 的 `PIDFController` 搭配 RawPower，擇一並於檔頭註明）實作閉迴路；啟動時把當下位置視為 0（需開機時砲台在中心位置，註解說明）。
- [ ] **Step 2:** 實作 `isTargetReachable` 與 `atTarget`；`setTargetRad` 對超限目標只夾限，不穿越。
- [ ] **Step 3: Checkpoint** — 編譯成功。上機項目（交給使用者）：先以低速、確認限位後，讓砲台轉到 ±45° 觀察是否到位、是否撞線。

---

### Task 8: Superstructure 與指令、RobotContainer 接線、loop time

**Files:**
- Create: `superstructure/Alliance.java`、`superstructure/Superstructure.java`、`command/AimCommand.java`、`util/LoopTimer.java`
- Modify: `command/ShootCommand.java`、`RobotContainer.java`、`MecanumTeleOp.java`、`Constants.java`（`Field`：`RED_GOAL_X/Y`、`BLUE_GOAL_X/Y`、`START_X/Y/HEADING`，皆占位）
- Test: `util/LoopTimerTest.java`

**Interfaces:**
- Consumes: 前面全部
- Produces:
  - `enum Alliance { RED, BLUE }`
  - `Superstructure(PoseEstimator, ShotSolver, TurretSubsystem, HoodSubsystem, FlywheelSubsystem, Telemetry)`（`SubsystemBase`）；`enum State { IDLE, AIMING }`；`void setState(State)`、`State getState()`、`void setAlliance(Alliance)`、`Alliance getAlliance()`、`boolean readyToShoot()`：AIMING 中且旋轉、仰角、飛輪皆到位，且（若 `Constants.Shooter.BLOCK_ON_STALE_POSE` 為 true）位姿修正年齡不超過 `POSE_STALE_S`；目標不可達時為 false
  - `AimCommand(Superstructure)`：`initialize` 設 AIMING，`end` 設 IDLE 並停飛輪；不 require 其他 subsystem 以外的資源（只 require `Superstructure`）
  - `ShootCommand(Superstructure, FeederSubsystem)`：`readyToShoot()` 為 true 才 `feed()`，否則 `stop()`；`end` 時 `stop()`
  - `LoopTimer`：`void tick(long nowNanos)`、`double avgMs()`（最近 100 次 tick 的平均）、`double maxMs()`、`void reset()`
- `Superstructure.periodic()`：IDLE 時不動作；AIMING 時以 `PoseEstimator` 的位姿與速度呼叫 `ShotSolver.solve`，再下達 `turret.setTargetRad(angle, feedforward)`、`hood.setAngleDeg`、`flywheel.setTargetRps`。
- `Constants.Shooter` 新增：`BLOCK_ON_STALE_POSE = false`（我的決定：預設只警告不擋射擊）、`POSE_STALE_S = 30`、`SOLVER_ITERATIONS = 3`。

- [ ] **Step 1: 寫測試** `LoopTimerTest`：依序 `tick(0)`、`tick(10e6)`、`tick(30e6)` → `avgMs()` = 15、`maxMs()` = 20；`reset()` 後 `avgMs()` = 0；第一次 `tick` 不產生間隔。
- [ ] **Step 2:** 執行 `--tests "*LoopTimerTest"`，預期失敗；實作 `LoopTimer`；預期通過。
- [ ] **Step 3:** 實作 `Superstructure`、`AimCommand`、改寫 `ShootCommand`。
- [ ] **Step 4:** 改寫 `RobotContainer`：建立順序為 Vision → PoseEstimator → 其他 subsystem → Superstructure（確保 `periodic` 順序與資料流一致）；按鍵——`Y` toggle `AimCommand`、`A` 按住 `ShootCommand`、`BACK`（操作手）切換聯盟、原有開車、吸球、慢速、Start 歸零航向保持不變；移除方向鍵調仰角（仰角改由 solver 控制）。聯盟與位姿估測狀態輸出到 telemetry。
- [ ] **Step 5:** `MecanumTeleOp.initialize()` 把所有 `LynxModule` 設為 `BulkCachingMode.MANUAL`；`run()` 開頭先對每個模組呼叫 `clearBulkCache()`，再 `super.run()`；以 `LoopTimer` 量測每個 loop，telemetry 顯示 `avgMs` 與 `maxMs`。
- [ ] **Step 6: Checkpoint** — 全部單元測試通過、編譯成功。上機項目（交給使用者）：開啟全部功能，記錄 loop time（驗收目標平均 ≤ 20 ms，暫定）；確認 `ShotTable`、`Constants.Field` 的占位值已換成實測值後，才進行射擊驗證。

---

### Task 9: 收尾

**Files:** `TeamCode/_backup_before_refactor/`

- [ ] **Step 1:** 搜尋 `TODO`、占位值，把仍為占位的 `Constants` 項目列成清單回報使用者（鏡頭外參、里程計參數、砲台行程、`ShotTable`、`Field` 座標、`TICKS_PER_REV_OUTPUT`、kP／kV）。
- [ ] **Step 2:** 使用者確認編譯與基本功能後，詢問是否刪除備份資料夾；未經確認不刪。
