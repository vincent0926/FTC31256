# FTC31256 專案交接（新對話第一則訊息：「請讀 docs/HANDOFF.md 後繼續」）

更新：2026-11-30。以程式碼為準；這份文件跟程式不一致時，相信程式。

## 1. 專案與工作方式
- FTC 機器人程式，在 `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`。**全域 CLAUDE.md 講的 FRC 電梯網站跟這個專案無關**。
- 函式庫：SolversLib 0.3.6（指令式架構）＋ Pedro Pathing core／revhub 3.0.2。
- **工作方式**：使用者自己寫程式，我給填空提示和解釋。只有使用者說「直接幫我改」或「你直接寫」時，才直接改檔。
- 用繁體中文回答。測試檔不寫。
- **期限**：12/6 隊內期限。「寫完」= 程式寫完、編譯通過；上機調參不算在內。
- 各子系統的參數都放 `Constants.java`，子系統裡不放數字。註解以程式為準。
- 編譯：在專案根目錄執行 `.\gradlew.bat :TeamCode:compileDebugJavaWithJavac -q`。最後一次 exit 0（2026-11-30）。
- Git：本機資料夾**是** git repo，remote 是 GitHub `vincent0926/FTC31256`，最後推上去的是 `87493b8`（包含第 6 節的修改）。 `docs/HANDOFF.md`、`TeamCode/_backup_before_refactor/`、`build-log.txt` 沒有上傳。`_backup_before_refactor` 要使用者確認後才能刪。
- 進度另外寫在一份 Google 文件，每次上傳 GitHub 時一起更新。

## 2. 硬體
麥克納姆底盤、兩顆里程計輪＋IMU（Pedro 兩輪定位器）、Limelight 3A（固定在底盤，只做 AprilTag 定位）、旋轉砲台（馬達＋馬達本身的編碼器，沒有外接編碼器，**開機時砲台必須擺正中間**）、仰角伺服、飛輪、軌道送球 Orbit、吸球 intake。
**Limelight 目前還沒在 Driver Hub 設定**，所以 `RobotContainer` 裡 `vision = null`。

## 3. 里程碑（使用者定案的順序）
M1 手動開車射擊 → M2 定位＋Pedro（做法 A）→ M3 TeleOp 自動瞄準 → M4 自動路線 → M5 視覺校正 → M6 邊走邊射 → M7 自動時看 tag 決定射擊邊（只需要 M4＋Limelight，可以提前）。
目前：M1～M3 的程式都寫完了；M4 已完成**只跑路徑的版本**（PathOnlyAuto），還沒加入機構。

## 4. 架構
Subsystem（只執行、擁有硬體）→ 服務（PoseEstimator、ShotSolver）→ Superstructure（狀態機 IDLE／AIMING，唯一同時指揮砲台、仰角、飛輪的地方）→ Command → RobotContainer（建物件、綁按鍵）。
`RobotContainer` 的建立順序就是 periodic 的執行順序：Vision → PoseEstimator → Drive、Intake、Orbit、Turret、Hood、Flywheel → Superstructure。
單位：位置英吋、角度弧度（Pedro）；仰角用度；飛輪用 RPS。

### 做法 A（底盤與 Pedro）
- 底盤馬達和 IMU **只由 Pedro 管**（`pedro/Constants.java`）。`DriveSubsystem` 不建馬達，只呼叫 `follower.manual(forward, strafe左正, turn逆時針正)`。
- `follower.update()` **只在 `PoseEstimator.periodic()` 呼叫**：follower 閒置（idle）時只跑 `localizer.update()`（因為 IDLE 時 update 會 stop 輪子），否則跑 `follower.update()`。
- `manual()` 只存指令，`update()` 才出力，所以有一圈的延遲。
- 按 Start 不重設 IMU，只記航向偏移 `headingOffsetRad`。
- `DriveSubsystem.drive(strafe右正, forward, turn順時針正)` 內部會轉成 Pedro 的方向，再用 (pose 航向 − 偏移) 旋轉成機器人座標。

## 5. 每個檔案的狀態
| 檔案 | 狀態／重點 |
|---|---|
| `Constants.java` | Drive、Intake、Orbit、Flywheel、Hood、Turret、Shooter（查表）、Vision、Field、Auto。標「需實測」的都是暫定值 |
| `pedro/Constants.java` | 底盤 FL/FR/BL/BRmotor（FR、BR 為 REVERSE）；里程計輪 xPod="FLmotor"、yPod="BRmotor" **是暫填的**；ticksToInches 0.002 暫定；IMU 方向 UP/LEFT；Foresight 12 項**全部是暫定值**。`create()` 參數順序：定位器、底盤、演算法 |
| `RobotContainer` | 4 個參數的版本給 TeleOp（綁按鍵，並從 PoseStorage 接手位姿）；5 個參數的版本 `bindControls=false` 給 Auto（不綁按鍵）。`vision = null` |
| `MecanumTeleOp` | bulk caching MANUAL、每圈 `clearBulkCache()`、顯示 loop ms |
| `subsystem/DriveSubsystem` | 做法 A，見第 4 節 |
| `subsystem/TurretSubsystem` | 使用者寫的（bug 已修）。DcMotorEx、RUN_WITHOUT_ENCODER，自己寫 P＋KV 前饋，功率限制在 MAX_POWER 0.3；限位 ±360°（**沒有滑環的話要縮小**）；`TICKS_PER_RAD = TICKS_PER_REV/(2π)` |
| `subsystem/Flywheel/Hood/Intake/Orbit` | 參數都讀 Constants。Hood 沒有回授，靠 SETTLE_MS 判斷到位；Orbit 停止時用 FLOAT（**球會滑進飛輪的話改 BRAKE**，待決定） |
| `subsystem/VisionSubsystem` | periodic 收有效結果（tag ≥1、staleness ≤100ms、時間戳去重）；`pollLatest()` 轉英吋和弧度後**經過 `FieldTransform.ftcToPedro`**，回傳 VisionMeasurement |
| `localization/PoseEstimator` | 唯一的位姿來源。periodic：更新 follower → 記錄 PoseHistory → 視覺量測通過 VisionGate 後，用 PoseCorrector 以增益修正（歷史樣本也一起平移）。vision 可以是 null。`setPose` 會同步 follower 並清空 history |
| `localization/FieldTransform` | 使用者寫的。`Pedro = R(θ)·FTC + (HALF_FIELD_IN, HALF_FIELD_IN)`，航向 = normalize(FTC 航向 + θ)，θ = `Constants.Field.FTC_TO_PEDRO_ROT_DEG`（目前是 0，要上機決定） |
| `localization/PoseStorage`（新） | static 變數。Auto 在 INIT 時清空，每圈 save；TeleOp 用 `take()` 取一次就清空 |
| `shooting/AngleMath` | normalize 到 (-π, π]、clamp、angleDiff，已驗證 |
| `shooting/ShotTable` | 三個 InterpLUT（仰角、轉速、飛行時間），超出範圍夾在端點 |
| `shooting/ShotSolver` | 迭代算虛擬目標 aim = goal − v·tof（SOLVER_ITERATIONS 次）；砲台角 = normalize(atan2 − heading)；前饋 = −omega |
| `superstructure/Superstructure` | IDLE：停飛輪、砲台回 0、return。AIMING：依聯盟選球門 → solve → 下達。`readyToShoot` = AIMING 且目標在限位內，且砲台、仰角、飛輪都到位。BLOCK_ON_STALE_POSE 還沒實作（M5） |
| `command/AimCommand` | 開始時 AIMING，結束時 IDLE（停飛輪交給 IDLE 處理） |
| `command/ShootCommand` | 按住時，readyToShoot 才送球 |
| `command/FollowPathCommand` | 占用 drive；`initialize` 呼叫 follow(path)；結束條件是 `!follower.following()`（不用 isBusy，因為 HOLD 時 isBusy 可能一直是 true）；被中斷才 stop，正常走完讓 Pedro HOLD 守住終點 |
| `auto/AutoPaths` | Visualizer 匯出的路線（原檔 `docs/auto/my_path.pp.json`）。類別名稱從 Paths 改成 AutoPaths 以避免衝突。起點 (57.96, 8.4, 270°)；8 段：path1、path2、penStroke、path4、path5、path6、penStroke_2、path8 |
| `auto/PathOnlyAuto` | initialize：清空 PoseStorage、`bindControls=false`、關視覺、setPose 到起點。**preRun()**（按 START 後）才 schedule 8 段路徑，每段 `.withTimeout(PATH_TIMEOUT_MS=5000)`。run：bulk cache 並存 PoseStorage。end()：follower.stop() |
| `util/LoopTimer` | 還沒實作，沒有程式使用（TeleOp 改用 ElapsedTime），可以不管 |

## 6. 2026-11-30 code review 後的修改（已在 87493b8 上傳）
1. Vision 接上 FieldTransform。
2. Auto 改在 `preRun()` 才排程。SolversLib 的 `schedule()` 會馬上呼叫 initialize，放在 initialize 裡的話，INIT 時就會開始 follow。
3. 新增 PoseStorage，讓 TeleOp 接手 Auto 的位姿。要在建 DriveSubsystem 之前 setPose，駕駛前方才會是 TeleOp 開始時的車頭方向。
4. `vision = null`。
5. 每段路徑加逾時（`Constants.Auto.PATH_TIMEOUT_MS`）。
6. 停車移到 OpMode 的 `end()`：`CommandScheduler.reset()` 不會呼叫指令的 end()。
7. 新增 `Constants.Field.HALF_FIELD_IN = 72`。

## 7. 已確認的函式庫行為（javap 或原始碼）
- SolversLib `CommandOpMode.runOpMode`：`initialize()` → INIT 期間迴圈呼叫 `initialize_loop()` → START 後呼叫一次 `preRun()` → 迴圈呼叫 `run()` → finally 依序呼叫 `end()`、`reset()`。原始碼在 `~/.gradle/.../org.solverslib/core/0.3.6/...-sources.jar`。
- SolversLib 有 `withTimeout(ms)`、`WaitUntilCommand`、`InterpLUT`（add 之後要 `createLUT()`，單調三次樣條）。
- Pedro 3.0.2：`new Follower(localizer, drivetrain, algorithm)`；`following()` = mode==FOLLOW；`isBusy()` 只有在 FOLLOW 且演算法忙碌時才是 true；`pose()`、`velocity()` 是場地座標；沒有 callback 或 marker，機構動作要寫在指令裡；`PoseFactory.degrees().of(x, y, deg)` 會把角度轉成弧度；`TwoWheelLocalizer.setPose` 會重設 pose 和編碼器，航向用 IMU 的差值累加，所以設定起始航向是可行的。
- Limelight：`getControlHubTimeStampNanos()` 是 currentTimeMillis×1e6，不能跟 nanoTime 相減；`getBotposeAvgDist()` 推測單位是公尺（未驗證）。

## 8. 座標系
- Pedro：原點在左下角，0～144 英吋，弧度，逆時針為正。FTC／Limelight：原點在場地中央。
- 決定 θ 的方法：車子沿 Pedro +x 方向平移至少 24 英吋，看 Limelight 位移的主要方向對應哪個 θ（0／90／180／270），再用 yaw 驗證；原地逆時針轉時 yaw 應該增加。只擺在場地中央無法判斷 θ。
- `Constants.Field`：RED_GOAL (0,144)、BLUE_GOAL (0,0)、START (72,72,0)，**都是暫定值**。

## 9. 還沒做的程式
- M4 加入機構的版本：在路段之間插入「瞄準 → 等 readyToShoot → 送球」，撿球的路段同時開吸球。**要先問使用者每段路要做什麼**，並等路線上機確認過再做。
- M5：視覺 BLOCK_ON_STALE_POSE；Limelight 設定好後把 `vision` 改回 `new VisionSubsystem(...)`。
- M6 邊走邊射：上機調參為主。M7：自動時看 tag 選邊。
- 選做：聯盟顯示和聯盟從 Auto 傳到 TeleOp（目前只有 PoseStorage 傳位姿）。

## 10. 上機待辦（依序）
1. 硬體名稱、馬達方向、IMU 方向；**確認里程計輪插在哪兩個 port**，填進 pedro/Constants。
2. MecanumTuner → TwoWheelTuner → ForesightTuner，把印出的設定貼回 pedro/Constants。
3. PathOnlyAuto：車子擺在 (57.96, 8.4, 270°)，有人守著停止鍵，旁邊淨空。觀察長路段是否逾時，必要時調大 PATH_TIMEOUT_MS。
4. 砲台：**先在停用狀態下確認方向**（方向反了，P 控制會全力往錯的方向轉），再量 TICKS_PER_REV、決定限位、調 KP／KV。
5. ShotTable 數據、球門座標。
6. Limelight 設定：USB 連筆電 → 設定 → AprilTag pipeline 開 Full 3D → 填鏡頭位置 → 載入場地地圖 → 插 Control Hub → 在 Driver Hub 命名為 `limelight-ftc`；之後決定 FieldTransform 的 θ。
7. 決定 Orbit 停止時用 FLOAT 還是 BRAKE。
