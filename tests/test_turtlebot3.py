from sim.turtlebot3 import namespaced_sdf

SDF = """<sdf><model name="turtlebot3_burger">
  <sensor name="tb3_imu" type="imu"><topic>imu</topic></sensor>
  <sensor name="lds" type="gpu_lidar"><topic>scan</topic><gz_frame_id>base_scan</gz_frame_id></sensor>
  <plugin name="gz::sim::systems::DiffDrive">
    <topic>cmd_vel</topic>
    <odom_topic>odom</odom_topic>
    <frame_id>odom</frame_id>
    <tf_topic>/tf</tf_topic>
  </plugin>
</model></sdf>"""


def test_namespaced_sdf_prefixes_every_topic():
    out = namespaced_sdf(SDF, "tb3")
    for tag, topic in [
        ("topic", "imu"),
        ("topic", "scan"),
        ("topic", "cmd_vel"),
        ("odom_topic", "odom"),
        ("tf_topic", "tf"),
    ]:
        assert f"<{tag}>/tb3/{topic}</{tag}>" in out
    assert "<topic>imu</topic>" not in out


def test_namespaced_sdf_leaves_frames_and_names_alone():
    out = namespaced_sdf(SDF, "tb3")
    assert "<frame_id>odom</frame_id>" in out
    assert "<gz_frame_id>base_scan</gz_frame_id>" in out
    assert 'name="turtlebot3_burger"' in out
