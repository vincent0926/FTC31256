package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Subsystem.Drive.DriveIO;
import org.firstinspires.ftc.teamcode.Subsystem.Drive.DriveIOSim;
import org.firstinspires.ftc.teamcode.Subsystem.Drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.Util.DriveUtil;
import org.junit.Before;
import org.junit.Test;

public class DriveSubsystemTest {

    private DriveIOSim simIO;
    private DriveSubsystem drive;

    @Before
    public void setUp() {
        simIO = new DriveIOSim();
        drive = new DriveSubsystem(simIO);
    }

    @Test
    public void testRobotCentricForward() {
        // 前進測試：四輪功率皆應為 +1.0
        drive.driveRobotCentric(1.0, 0.0, 0.0);
        drive.periodic();

        DriveIO.DriveIOInputs inputs = drive.getInputs();
        assertEquals(1.0, inputs.flAppliedPower, 1e-4);
        assertEquals(1.0, inputs.frAppliedPower, 1e-4);
        assertEquals(1.0, inputs.blAppliedPower, 1e-4);
        assertEquals(1.0, inputs.brAppliedPower, 1e-4);
    }

    @Test
    public void testRobotCentricStrafeRight() {
        // 向右橫移測試：FL=+1, FR=-1, BL=-1, BR=+1
        drive.driveRobotCentric(0.0, 1.0, 0.0);
        drive.periodic();

        DriveIO.DriveIOInputs inputs = drive.getInputs();
        assertEquals(1.0, inputs.flAppliedPower, 1e-4);
        assertEquals(-1.0, inputs.frAppliedPower, 1e-4);
        assertEquals(-1.0, inputs.blAppliedPower, 1e-4);
        assertEquals(1.0, inputs.brAppliedPower, 1e-4);
    }

    @Test
    public void testRobotCentricRotateRight() {
        // 原地順時針自轉測試：FL=+1, FR=-1, BL=+1, BR=-1
        drive.driveRobotCentric(0.0, 0.0, 1.0);
        drive.periodic();

        DriveIO.DriveIOInputs inputs = drive.getInputs();
        assertEquals(1.0, inputs.flAppliedPower, 1e-4);
        assertEquals(-1.0, inputs.frAppliedPower, 1e-4);
        assertEquals(1.0, inputs.blAppliedPower, 1e-4);
        assertEquals(-1.0, inputs.brAppliedPower, 1e-4);
    }

    @Test
    public void testPowerNormalization() {
        // 當前進、側移、轉向疊加時，最大功率應被正規化至 1.0，無截波失真
        drive.driveRobotCentric(1.0, 1.0, 1.0);
        drive.periodic();

        DriveIO.DriveIOInputs inputs = drive.getInputs();
        assertTrue(Math.abs(inputs.flAppliedPower) <= 1.0);
        assertTrue(Math.abs(inputs.frAppliedPower) <= 1.0);
        assertTrue(Math.abs(inputs.blAppliedPower) <= 1.0);
        assertTrue(Math.abs(inputs.brAppliedPower) <= 1.0);
    }

    @Test
    public void testSlowMode() {
        // 慢速模式：最大功率應被縮放為 SLOW_MODE_SPEED (0.4)
        drive.setSlowMode(true);
        drive.driveRobotCentric(1.0, 0.0, 0.0);
        drive.periodic();

        DriveIO.DriveIOInputs inputs = drive.getInputs();
        assertEquals(DriveConstants.SLOW_MODE_SPEED, inputs.flAppliedPower, 1e-4);
        assertEquals(DriveConstants.SLOW_MODE_SPEED, inputs.frAppliedPower, 1e-4);
    }

    @Test
    public void testJoystickDeadband() {
        // 死區內的小漂移應被濾除為 0.0
        assertEquals(0.0, DriveUtil.applyDeadband(0.02, 0.05), 1e-6);
        assertEquals(0.0, DriveUtil.applyDeadband(-0.04, 0.05), 1e-6);

        // 死區外的數值應正常平滑輸出
        assertTrue(DriveUtil.applyDeadband(0.5, 0.05) > 0.0);
        assertTrue(DriveUtil.applyDeadband(-0.5, 0.05) < 0.0);
    }

    @Test
    public void testSimOdometryIntegration() throws InterruptedException {
        // 模擬環境下驅動應累加輪子位置
        drive.driveRobotCentric(1.0, 0.0, 0.0);
        Thread.sleep(50);
        drive.periodic();

        DriveIO.DriveIOInputs inputs = drive.getInputs();
        assertTrue("Wheel positions should increase after moving forward", inputs.flPositionRad > 0.0);
    }
}
