package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/**
 * 自動路線（Pedro 座標，英吋、度）。由 Pedro Pathing Visualizer「Export Java code」產生，原檔 my_path.pp.json。
 * 只改了兩處讓它能編譯：類別名稱從 Paths 改成 AutoPaths（原本跟 com.pedropathing.api.Paths 同名會衝突）、
 * 拿掉重複的 import static。座標與航向都沒動；改路線時在 Visualizer 改完重新匯出，貼回下面的區塊。
 *
 * 路段順序：path1 → path2 → penStroke → path4 → path5 → path6 → penStroke_2 → path8
 * 自動路線的起始位姿要設成 START（PoseEstimator.setPose），不然 Pedro 會以為車子在別的地方。
 */
public class AutoPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    /** 起點：自動開始前，PoseEstimator 要 setPose 成這個位姿 */
    public final Pose start = poseFactory.of(57.9604, 8.4, 270);

    // ---- 以下由 Visualizer 匯出 ----
    private final Pose path1 = poseFactory.of(8.6543, 19.1258, 270);
    private final Pose point2Start = poseFactory.of(8.6543, 19.1258, 270);
    private final Pose point2 = poseFactory.of(8.5833, 8.8715, 270);
    private final Pose penStroke = poseFactory.of(47.1327, 118.2676, 90);
    private final Pose penStrokeThrough1 = poseFactory.of(13.9945, 39.3302, 0);
    private final Pose penStrokeThrough2 = poseFactory.of(20.2171, 67.1978, 0);
    private final Pose penStrokeThrough3 = poseFactory.of(25.2726, 85.0411, 0);
    private final Pose penStrokeThrough4 = poseFactory.of(29.4341, 99.2554, 0);
    private final Pose penStrokeSegment1Start = poseFactory.of(47.1327, 118.2676, 270);
    private final Pose penStrokeSegment1End = poseFactory.of(47.1327, 118.2676, 270);
    private final Pose penStrokeSegment2Start = poseFactory.of(47.1327, 118.2676, 270);
    private final Pose penStrokeSegment2End = poseFactory.of(47.1327, 118.2676, 90);
    private final Pose point4Start = poseFactory.of(47.1327, 118.2676, 90);
    private final Pose point4 = poseFactory.of(47.0339, 128.672, 90);
    private final Pose point5 = poseFactory.of(16.6073, 46.5389, 180);
    private final Pose point5Segment1Start = poseFactory.of(16.6073, 46.5389, 90);
    private final Pose point5Segment1End = poseFactory.of(16.6073, 46.5389, 90);
    private final Pose point5Segment2Start = poseFactory.of(16.6073, 46.5389, 90);
    private final Pose point5Segment2End = poseFactory.of(16.6073, 46.5389, 180);
    private final Pose point6Start = poseFactory.of(16.6073, 46.5389, 180);
    private final Pose point6 = poseFactory.of(12.8029, 46.54, 180);
    private final Pose penStroke_2 = poseFactory.of(46.3963, 107.7739, 270);
    private final Pose penStroke_2Through1 = poseFactory.of(24.6724, 55.6632, 0);
    private final Pose penStroke_2Through2 = poseFactory.of(23.9225, 71.3084, 0);
    private final Pose penStroke_2Through3 = poseFactory.of(24.2682, 84.7252, 0);
    private final Pose penStroke_2Through4 = poseFactory.of(33.2698, 98.1729, 0);
    private final Pose penStroke_2Segment1Start = poseFactory.of(46.3963, 107.7739, 180);
    private final Pose penStroke_2Segment1End = poseFactory.of(46.3963, 107.7739, 180);
    private final Pose penStroke_2Segment2Start = poseFactory.of(46.3963, 107.7739, 180);
    private final Pose penStroke_2Segment2End = poseFactory.of(46.3963, 107.7739, 270);
    private final Pose point8Start = poseFactory.of(46.3963, 107.7739, 270);
    private final Pose point8 = poseFactory.of(9.8557, 99.0895, 270);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path penStroke() {
        return Paths.through(point2, penStrokeThrough1, penStrokeThrough2, penStrokeThrough3, penStrokeThrough4, penStroke).heading(Interpolator.piecewise().until(0.3, Interpolator.linear(penStrokeSegment1Start, penStrokeSegment1End)).until(1, Interpolator.linear(penStrokeSegment2Start, penStrokeSegment2End)));
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).heading(Interpolator.piecewise().until(0.4, Interpolator.linear(point5Segment1Start, point5Segment1End)).until(1, Interpolator.linear(point5Segment2Start, point5Segment2End)));
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path penStroke_2() {
        return Paths.through(point6, penStroke_2Through1, penStroke_2Through2, penStroke_2Through3, penStroke_2Through4, penStroke_2).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(penStroke_2Segment1Start, penStroke_2Segment1End)).until(1, Interpolator.linear(penStroke_2Segment2Start, penStroke_2Segment2End)));
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }
}
