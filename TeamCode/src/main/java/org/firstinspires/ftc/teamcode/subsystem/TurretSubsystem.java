package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.shooting.AngleMath;

/**
 * 旋轉砲台。角度（弧度）以車頭方向為 0，逆時針為正。
 *
 * ── 為什麼開機要擺正 ──
 * 馬達編碼器是「增量式」：只知道開機後轉了多少，不知道絕對角度。
 * 建構子 STOP_AND_RESET_ENCODER 把開機當下的位置當成 0，所以開機時砲台沒對準車頭，之後每個角度都會差同樣的量。
 *
 * ── 控制方式：P 控制 ＋ 速度前饋 ──
 *   功率 = KP × 角度誤差 ＋ KV × 前饋角速度，最後夾在 ±MAX_POWER
 *  - P（回授）：差越多推越大力，把砲台拉回目標
 *  - 前饋：車身在轉時（ShotSolver 給 −omega），目標角度一直在跑，只靠 P 會永遠落後一點；
 *    前饋直接給「跟上這個轉速所需的功率」，P 只要修剩下的小誤差。KV 先是 0，M6 再調。
 *  - 不用 RUN_TO_POSITION：SDK 內建的位置模式不能加前饋，所以自己寫
 *  - ⚠ 第一次上機先確認方向：方向反了，P 控制會越推越遠，一路全力轉到底
 *
 * ── 限位與等效角（選最近路徑）──
 * 同一個方向可以寫成很多個角度（rad、rad ± 2π、rad ± 4π…）。setTargetRad 會把它們全列出來，
 * 只留在 MIN_RAD～MAX_RAD 內的，再選「離目前砲台角度最近」的那一個。
 *  - 例：砲台在 350°，目標 370° → 等效角 10° 在限位內且更近，所以砲台會往回轉，不會繼續往 370° 去
 *  - 球門在正後方時，目標在 +179° 和 −179° 之間跳，砲台會選近的那邊，不會整圈追過去
 *  - 限位永遠不會被穿越（避免扯斷線材）；限位寬度小於一圈時，有些方向會根本沒有等效角在範圍內
 * 完全沒有等效角在限位內時，才退回「夾在邊界」，isTargetReachable() 會回傳 false，Superstructure 靠它擋射擊。
 */
public class TurretSubsystem extends SubsystemBase {

    private final Telemetry telemetry;
    // 參數都在 Constants.Turret；這裡只放換算結果
    private static final double TICKS_PER_RAD = Constants.Turret.TICKS_PER_REV / (2 * Math.PI);

    private final DcMotorEx motor;
    private double targetRad;
    private double ffRadPerSec = 0;
    private boolean enabled = false;   // stop() 之後不再出力

    public TurretSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        motor = hardwareMap.get(DcMotorEx.class, Constants.Turret.MOTOR);
        motor.setDirection(Constants.Turret.DIRECTION);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * 在限位內找 rad 的所有等效角（rad + k×2π），回傳離目前砲台角度最近的那個；
     * 限位內完全沒有等效角就回傳 NaN。
     */
    private double resolveEquivalent(double rad) {
        double twoPi = 2 * Math.PI;
        int kLow = (int) Math.ceil((Constants.Turret.MIN_RAD - rad) / twoPi);
        int kHigh = (int) Math.floor((Constants.Turret.MAX_RAD - rad) / twoPi);
        double current = getAngleRad();
        double best = Double.NaN;
        double bestDist = Double.MAX_VALUE;
        for (int k = kLow; k <= kHigh; k++) {
            double candidate = rad + k * twoPi;
            double dist = Math.abs(candidate - current);
            if (dist < bestDist) {
                bestDist = dist;
                best = candidate;
            }
        }
        return best;
    }

    public void setTargetRad(double rad, double feedforwardRadPerSec) {
        double resolved = resolveEquivalent(rad);
        if (Double.isNaN(resolved)) {
            // 沒有任何等效角在限位內：停在邊界
            resolved = AngleMath.clamp(rad, Constants.Turret.MIN_RAD, Constants.Turret.MAX_RAD);
        }
        targetRad = resolved;
        ffRadPerSec = feedforwardRadPerSec;
        enabled = true;
    }

    /** 原始編碼器 tick（校正 TICKS_PER_REV 用：手轉砲台一圈看這個數字增加多少） */
    public int getRawTicks() {
        return motor.getCurrentPosition();
    }

    public double getTargetRad() {
        return targetRad;
    }

    public double getAngleRad() {
        return motor.getCurrentPosition() / TICKS_PER_RAD;
    }
    public boolean atTarget() {
        return Math.abs(targetRad - getAngleRad()) <= Constants.Turret.TOLERANCE_RAD;
    }
    public boolean isTargetReachable(double rad) {
        return !Double.isNaN(resolveEquivalent(rad));   // 任何一個等效角在限位內就算到得了
    }
    public void stop() {
        enabled = false;
        motor.setPower(0);
    }
    @Override
    public void periodic() {
        if (!enabled) return;

        double error = targetRad - getAngleRad();
        double power = Constants.Turret.KP * error + Constants.Turret.KV * ffRadPerSec;
        power = AngleMath.clamp(power, -Constants.Turret.MAX_POWER, Constants.Turret.MAX_POWER);
        motor.setPower(power);

        telemetry.addData("turret deg", Math.toDegrees(getAngleRad()));
        telemetry.addData("turret target deg", Math.toDegrees(targetRad));
    }
}
