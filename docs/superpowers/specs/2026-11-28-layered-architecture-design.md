# TeamCode 分層架構重構設計

日期：2026-11-28｜狀態：待使用者確認

## 1. 目的與原因

機器已經有旋轉砲台（旋轉、仰角、飛輪）、導軌、intake、兩顆里程計、一顆固定在底盤上的 AprilTag 鏡頭。
目標是做到**移動中射擊（shoot on the move）**，且**定點射擊穩定**。

目前的程式是 FRC 式指令架構（RobotContainer + Subsystem + Command），但只有 Drive 與 Feeder，
Pedro 的 `Constants.create()` 還是空殼，沒有視覺、沒有位姿估測、沒有射擊解算。
移動中射擊需要「準確的位姿 + 底盤速度 + 彈道補償」，所以要先把這些層次分清楚，再往裡面加功能。

## 2. 目標、非目標、反目標

**目標**
- 位姿只有一個來源（`PoseEstimator`），由 Pedro 里程計加 AprilTag 修正組成。
- 射擊算法（`ShotSolver`）是純計算，不依賴硬體，能在電腦上單元測試。
- Subsystem 只執行目標值，不做決策。
- 每個 loop 的延遲可量測，並有明確的預算。

**非目標**
- 自動撿球與球的顏色辨識：只剩一顆鏡頭，這個賽季不做。
- 用砲台上的鏡頭做最終瞄準微調（以後可以加，不影響本架構）。
- 外接運算硬體（Limelight 等）。

**反目標（技術上能動但算失敗）**
- 在 `periodic()` 裡等視覺結果，拖慢整個排程器迴圈。
- 位姿被 AprilTag 突然硬設而跳動，導致砲台亂轉。
- 射擊算法寫在 Command 裡，無法單獨測試或調參。

## 3. 限制

- 函式庫：SolversLib 0.3.6、Pedro Pathing（0.3.6 對應版本）。
- 里程計：兩顆 odometry pod 加 IMU 航向，航向會漂移，所以 tag 修正更重要。
- 只有一顆 webcam，固定在底盤上；機器人背對目標時看不到 tag。
- 沒有網路與外接運算，所有運算在 Control Hub 上。

## 4. 做法比較

| 做法 | 內容 | 取捨 |
|---|---|---|
| **A 分層、狀態集中（選定）** | Hardware subsystems → Services（PoseEstimator、ShotSolver）→ Superstructure/Commands → RobotContainer | 檔案較多，但可測試、職責清楚 |
| B 單一大 Superstructure | 砲台、導軌、intake 合為一個狀態機 | 協調簡單，但類別會膨脹，難測試 |
| C 維持現狀，算法放 ShootCommand | 改動最少 | 算法綁死在 command，難調參與測試 |

選 A，由使用者在對話中決定。

## 5. 架構

```
RobotContainer（綁按鍵、建立物件）
  └ Commands / Superstructure（狀態機：待機 → 吸球 → 瞄準 → 射擊）
       ├ ShotSolver      純計算：位姿＋底盤速度 → 旋轉角、仰角、轉速、可射擊判定
       ├ PoseEstimator   Pedro 里程計＋AprilTag 修正，唯一的位姿來源
       └ Subsystems      Drive｜Intake｜Feeder｜Turret｜Hood｜Flywheel｜Vision
```

### 套件配置（建議）
```
teamcode/
  RobotContainer.java
  Constants.java            依機構拆成巢狀類別（Drive、Turret、Hood、Flywheel、Vision、Field…）
  subsystem/                Drive、Intake、Feeder、Turret、Hood、Flywheel、Vision
  command/                  DriveCommand、ShootCommand（改為呼叫 Superstructure）、IntakeCommand…
  superstructure/           Superstructure（狀態機）
  localization/             PoseEstimator、PoseHistory
  shooting/                 ShotSolver、ShotTable（距離→仰角、轉速、飛行時間）
  pedro/                    Constants（補完 Follower 與 localizer）
```
現有 `Subsystem/`、`Commands/` 資料夾名稱大小寫不一致，重構時一併改成小寫（我的決定）。

### 各層職責

**Subsystems（只執行）**
- `Turret`：目標角度、位置閉迴路、軟體限位。
- `Hood`：目標仰角。
- `Flywheel`：目標轉速（內建速度模式），提供「轉速是否到位」。
- `Feeder`、`Intake`：開關與方向。
- `Vision`：背景處理 AprilTag，`periodic()` 只讀「最新一筆已算好的結果」，附影格時間戳；不阻塞。
- `Drive`：場地坐標系驅動（現有），提供底盤速度給 ShotSolver。

**PoseEstimator**
- 每個 loop 呼叫一次 `follower.update()`（由 PoseEstimator 或 Drive 統一擁有，不可兩處各呼叫）。
- 保存近期位姿歷史（環形緩衝，帶時間戳）。
- 收到 tag 量測時：取出影格時間點的歷史位姿，算出「修正量」，再加到**目前**位姿上。這樣做才補償了影像延遲。
- 採用條件（過濾）：底盤速度低於門檻、偵測到的 tag 數量或決策分數足夠、距離不超過上限。任一不符就丟棄。
- 融合方式：以增益混合（逐步拉近），不直接硬設，避免位姿跳動。航向修正的增益比位置低（我的決定，待上機調整）。
- 長時間沒有 tag：純靠里程計，並記錄「距上次修正的時間」供 Superstructure 判斷可信度。

**ShotSolver（純 Java，不 import FTC SDK）**
- 輸入：機器人位姿、底盤速度（場地坐標）、目標位置、聯盟。
- 以迭代方式補償飛行時間：
  1. 以目前距離從 `ShotTable` 查出飛行時間 t。
  2. 虛擬目標 = 真實目標 − 底盤速度 × t。
  3. 以虛擬目標重新算距離，重複 2–3 次。
- 輸出：旋轉角（相對底盤，扣掉底盤航向）、仰角、飛輪轉速。
- 旋轉角速度前饋：用底盤角速度反向補償，減少砲台追不上的誤差。
- `ShotTable`：距離對應仰角、轉速、飛行時間的查表，線性插值；資料來自實測。

**Superstructure（狀態機）**
- 狀態：`IDLE`、`INTAKING`、`AIMING`、`SHOOTING`。
- 射擊放行條件：旋轉誤差、仰角誤差、轉速誤差都在容許範圍，且位姿可信。條件不符不餵球。
- 其他程式只透過它下指令，不直接操作多個 subsystem。

### 延遲與 CPU 預算
- **Lynx bulk caching**：設為手動模式，每個 loop 開頭統一清除快取。多顆馬達與編碼器的讀取是 loop time 的主要成本，這是第一優先。
- 視覺：一顆 webcam，640×480 以下、MJPEG、開 decimation；比賽時關閉 LiveView。處理在 VisionPortal 自己的執行緒。
- 主迴圈禁止 `sleep` 或任何等待視覺的動作。
- 量測：每個 loop 計算並輸出 loop time（平均與最大值），驗收時對照下方目標。

## 6. 驗收標準

- 專案能編譯，現有的底盤驅動行為不變。
- `ShotSolver` 與 `PoseEstimator`（含歷史補償）有單元測試；測試使用已知答案，例如靜止時虛擬目標等於真實目標、等速移動時偏移量等於速度乘飛行時間。
- 上機：teleop 開啟全部功能時，loop time 平均不超過 **20 ms**（暫定目標，待量測後調整）。
- 上機：定點射擊重複性、移動中射擊命中率，由隊上實測記錄，標準另訂。

## 7. 我做的決定（請檢查）

1. 資料夾與套件名稱統一小寫。
2. tag 航向修正增益低於位置增益。
3. loop time 暫定 20 ms 作為驗收目標。
4. 聯盟只用於「目標位置與場地鏡射」，由 init 階段手動選擇。
5. 現有 `FeederSubsystem` 沿用，不改名。
6. 目前專案樹裡找不到 `ShooterSubsystem`（先前紀錄有提到，但檔案不在）。重構時依本設計重新建立 `Flywheel`、`Turret`、`Hood`，不沿用舊程式。

## 8. 待使用者確認

已確認：
- 射擊時機器人本體朝向得分區那一側，鏡頭朝同一側，鏡頭外參做成常數。
- Pedro localizer 為兩輪加 IMU（`TwoWheelLocalizer`），輪子參數與偏移量需要實測（可用現有 `TwoWheelTuner`）。

仍未知（先用安全預設，不阻擋實作）：
1. 旋轉砲台的角度範圍：使用者尚不確定。`Turret` 以 `MIN_ANGLE`、`MAX_ANGLE` 常數做軟體限位，預設採**有限位**（較安全），
   上機量測實際行程後填入；若實際可連續旋轉，再另開需求加入繞行策略。
2. `ShotTable` 需要實測資料（距離、仰角、轉速、飛行時間），由隊上量測後填入；實作期間先用占位資料並標註。

## 9. 交給實作者決定的部分

- 各 subsystem 的 PID／前饋參數與初始值。
- 環形緩衝的長度與時間戳來源的細節。
- 單元測試框架配置（JUnit 放在 `TeamCode/src/test`）。
