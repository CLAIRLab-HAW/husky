"""Mock and robot drive the SAME driver -- that is the whole point.

When mock and real diverge, nothing says so: a container can deliver no finger joint at all to the twin, and only an
E2E test would notice.  Here the non-divergence therefore becomes the test condition: everything except the packet
source has to be byte for byte the same in both cases.

Needs neither ROS nor Docker.
"""

import copy
import dataclasses

import pytest
import yaml

from husky_lidar import models, wiring
from husky_lidar import rslidar as rc

#: Any robot's namespace: the template names none.
NS = "some_robot"


@pytest.fixture
def template() -> dict:
    return yaml.safe_load(rc.TEMPLATE_PATH.read_text(encoding="utf-8"))


def test_online_selects_the_device(template):
    out = rc.render(template, models.RS16, namespace=NS)
    assert out["common"]["msg_source"] == rc.MSG_SOURCE_ONLINE


def test_pcap_selects_the_file(template):
    out = rc.render(template, models.RS16, namespace=NS, pcap_path="/data/rs16_labor.pcap")
    assert out["common"]["msg_source"] == rc.MSG_SOURCE_PCAP
    assert out["lidar"][0]["driver"]["pcap_path"] == "/data/rs16_labor.pcap"


def test_online_carries_no_pcap_path(template):
    out = rc.render(template, models.RS16, namespace=NS)
    assert "pcap_path" not in out["lidar"][0]["driver"], (
        "A pcap_path in the online configuration is a trap: it looks harmless "
        "and decides nothing, until somebody changes msg_source."
    )


def test_only_the_packet_source_differs(template):
    """The core: everything except the source is identical in mock and live."""
    online = rc.render(copy.deepcopy(template), models.RS16, namespace=NS)
    pcap = rc.render(copy.deepcopy(template), models.RS16, namespace=NS, pcap_path="/data/x.pcap")

    online["common"].pop("msg_source")
    pcap["common"].pop("msg_source")
    pcap["lidar"][0]["driver"].pop("pcap_path")
    pcap["lidar"][0]["driver"].pop("pcap_repeat")
    pcap["lidar"][0]["driver"].pop("pcap_rate")

    assert online == pcap


def test_the_device_type_is_the_models_on_both_paths(template):
    for pcap in (None, "/data/x.pcap"):
        out = rc.render(copy.deepcopy(template), models.RS16, namespace=NS, pcap_path=pcap)
        assert out["lidar"][0]["driver"]["lidar_type"] == "RS16"


def test_the_template_names_no_device_type(template):
    """The model is robot.yaml's to name; a lidar_type in the template could disagree with it."""
    assert "lidar_type" not in template["lidar"][0]["driver"]


def test_a_model_of_another_driver_is_refused(template):
    other = dataclasses.replace(models.RS16, name="other", driver="other")
    with pytest.raises(ValueError, match="rslidar_sdk"):
        rc.render(template, other, namespace=NS)


def test_the_frame_stays_canonical_on_both_paths(template):
    """lidar3d_0_laser is the name robot.yaml generates -- if the driver
    deviates from it, tf2 does not find the point cloud and nobody says so."""
    for out in (
        rc.render(copy.deepcopy(template), models.RS16, namespace=NS),
        rc.render(copy.deepcopy(template), models.RS16, namespace=NS, pcap_path="/data/x.pcap"),
    ):
        assert out["lidar"][0]["ros"]["ros_frame_id"] == wiring.LIDAR_FRAME == "lidar3d_0_laser"


def test_a_template_without_lidar_section_is_refused():
    with pytest.raises(ValueError, match="lidar"):
        rc.render({"common": {}}, models.RS16, namespace=NS)


def test_a_template_without_common_section_is_refused():
    with pytest.raises(ValueError, match="common"):
        rc.render({"lidar": [{}]}, models.RS16, namespace=NS)


def test_write_resolved_produces_loadable_yaml():
    out = rc.write_resolved(models.RS16, namespace=NS, pcap_path="/data/rs16_labor.pcap")
    try:
        loaded = yaml.safe_load(out.read_text(encoding="utf-8"))
    finally:
        out.unlink()
    assert loaded["common"]["msg_source"] == rc.MSG_SOURCE_PCAP


def test_two_launches_of_one_model_keep_their_own_files():
    """Same model, different namespace and recording: neither may overwrite the other's configuration."""
    first = rc.write_resolved(models.RS16, namespace="robot_a")
    second = rc.write_resolved(models.RS16, namespace="robot_b", pcap_path="/data/x.pcap")
    try:
        assert first != second
        topics = [yaml.safe_load(p.read_text(encoding="utf-8"))["lidar"][0]["ros"] for p in (first, second)]
        assert [t["ros_send_point_cloud_topic"].split("/")[1] for t in topics] == ["robot_a", "robot_b"]
    finally:
        first.unlink()
        second.unlink()


def test_the_template_leaves_the_frame_to_the_wiring():
    template = yaml.safe_load(rc.TEMPLATE_PATH.read_text(encoding="utf-8"))
    assert "ros_frame_id" not in template["lidar"][0]["ros"]


def test_the_points_topic_is_rendered_under_the_namespace():
    """The template names no topic; the driver publishes the rendered one as it stands, so it is absolute."""
    template = yaml.safe_load(rc.TEMPLATE_PATH.read_text(encoding="utf-8"))
    assert "ros_send_point_cloud_topic" not in template["lidar"][0]["ros"]
    out = rc.render(template, models.RS16, namespace=NS)
    assert out["lidar"][0]["ros"]["ros_send_point_cloud_topic"] == f"/{NS}/{wiring.points_topic()}"
