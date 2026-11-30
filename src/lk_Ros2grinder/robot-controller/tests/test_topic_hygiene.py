"""Production builds must not publish high-rate topics with no consumers."""

from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
WS = ROOT.parent


def test_tilt_cloud_output_can_be_disabled_for_non_corrected_profiles():
    source = (
        ROOT / "sbRosPackage/lidar_tilt_correction/src/"
        "lidar_tilt_correction_node.cpp"
    ).read_text(encoding="utf-8")
    start = (ROOT / "start.sh").read_text(encoding="utf-8")
    apply = (ROOT / "app/services/lidar_apply.py").read_text(encoding="utf-8")

    assert 'declare_parameter<bool>("publish_cloud", true)' in source
    assert "if (publish_cloud_)" in source
    assert "cloud_pub_->get_subscription_count() > 0" in source
    assert "_PUBLISH_TILT_CLOUD=false" in start
    assert "-p publish_cloud:=$_PUBLISH_TILT_CLOUD" in start
    assert "-p publish_cloud:={publish_cloud}" in apply


def test_human_tracker_keeps_only_obstacle_output_by_default():
    launch = (
        WS
        / "hl_ws/LiDAR_Human_Tracker_ROS2-main/"
        "launch/human_tracker.launch.py"
    ).read_text(encoding="utf-8")
    detector = (
        WS
        / "hl_ws/LiDAR_Human_Tracker_ROS2-main/"
        "src/nodes/detector_node.cpp"
    ).read_text(encoding="utf-8")
    tracker = (
        WS
        / "hl_ws/LiDAR_Human_Tracker_ROS2-main/"
        "src/nodes/tracker_node.cpp"
    ).read_text(encoding="utf-8")

    assert "group_cluster_node" not in launch
    assert 'declare_parameter("publish_markers", false)' in detector
    assert 'declare_parameter("publish_human_clouds", false)' in detector
    assert 'declare_parameter("publish_markers", false)' in tracker
    assert "if (marker_pub_)" in detector
    assert "if (human_cloud_pub_)" in detector
    assert "if (tracked_marker_pub_)" in tracker


def test_points_raw_and_debug_trail_are_not_created_by_default():
    config = (
        WS / "hl_ws/lightning-lm-master/config/default_livox.yaml"
    ).read_text(encoding="utf-8")
    loc = (
        WS / "hl_ws/lightning-lm-master/src/core/system/loc_system.cc"
    ).read_text(encoding="utf-8")
    slam = (
        WS / "hl_ws/lightning-lm-master/src/core/system/slam.cc"
    ).read_text(encoding="utf-8")
    odom = (
        WS / "hl_ws/boustrophedon_navigation/"
        "boustrophedon_navigation/odom_offset.py"
    ).read_text(encoding="utf-8")
    odom_yaml = (
        WS / "hl_ws/boustrophedon_navigation/config/odom_offset.yaml"
    ).read_text(encoding="utf-8")

    assert 'lidar_topic: ""' in config
    assert "if (!cloud_topic_.empty())" in loc
    assert "if (!cloud_topic_.empty())" in slam
    assert "declare_parameter('publish_trail', False)" in odom
    assert "publish_trail: false" in odom_yaml


def test_wall_scan_raw_and_display_topics_are_separate():
    tilt = (
        ROOT / "sbRosPackage/lidar_tilt_correction/src/"
        "lidar_tilt_correction_node.cpp"
    ).read_text(encoding="utf-8")
    bridge = (
        ROOT.parents[1] / "Common/python/sbkit/ros/vendors/grinder/bridge.py"
    ).read_text(encoding="utf-8")
    route = (ROOT / "app/routes/mapLoc.py").read_text(encoding="utf-8")

    assert '"wall_scan_display_out", "/wall_scan_display"' in tilt
    assert "wall_scan_pub_->publish(scan)" in tilt
    assert "wall_scan_display_pub_->publish(scan)" in tilt
    assert "wall_scan_clear_translation_m" in tilt
    assert "wall_scan_clear_yaw_deg" in tilt
    assert "wall_pose_pub_" not in tilt
    assert "/wall_loc/pose" not in tilt
    assert "/wall_loc/valid" not in tilt
    assert "/wall_loc/status" not in tilt
    assert '"/wall_scan_display"' in bridge
    assert 'get_last_message("/wall_scan_display")' in route


def test_region_speed_only_update_does_not_reset_widths():
    source = (
        ROOT / "sbRosPackage/robot_actions/robot_actions/servers/region_server.py"
    ).read_text(encoding="utf-8")

    assert 'if "working_width" in req:' in source
    assert 'if "robot_width" in req:' in source
    assert 'req.get("working_width", 2.0)' not in source
    assert 'req.get("robot_width", 2.5)' not in source
