"""rslidar_sdk, RoboSense's driver: the one place where mock and robot are allowed to differ.

rslidar_sdk takes ONE yaml file via the ROS parameter ``config_path`` and knows no way to override individual keys.
Whoever wants to drive mock and live from a single source anyway therefore has to render the file instead of
duplicating it -- two maintained yaml files would be exactly the drift source this undertaking sets out to avoid.  The
same template serves every RoboSense model; the model's ``device_type`` goes into ``lidar_type`` as it is rendered.

ROS-free and therefore testable on the Mac.
"""

from __future__ import annotations

import os
import tempfile
from pathlib import Path

import yaml

from husky_lidar import share, wiring
from husky_lidar.models import LidarModel

#: Values of common.msg_source.  The order of the log lines in the binary is
#: "Online LiDAR", "ROS", "Pcap" -- so 1, 2, 3.  That is verified against the
#: start-up line of the running node, not here.
MSG_SOURCE_ONLINE = 1
MSG_SOURCE_ROS = 2
MSG_SOURCE_PCAP = 3

#: How fast the recording is played back relative to real time.
#: 1 = real time.  Faster would be worthless for Nav2: the costmap reckons in
#: seconds, not in frames.
PCAP_RATE = 1

TEMPLATE_PATH = share() / "config" / "rslidar.yaml"


def render(template: dict, model: LidarModel, *, namespace: str, pcap_path: str | None = None) -> dict:
    """Sets the device type, the packet source and the points topic in a loaded template.

    The topic is spelled absolute under ``namespace``, the robot's: the driver publishes it as it stands.
    ``pcap_path=None`` ─▶ the device.  Otherwise ─▶ the recording.  The template is modified and returned (the caller
    hands over a freshly loaded dict anyway).
    """
    if model.driver != "rslidar":
        raise ValueError(f"{model.name} is driven by {model.driver}, not by rslidar_sdk")
    if "common" not in template:
        raise ValueError(
            "Template without a 'common' section -- rslidar_sdk finds msg_source "
            "there and would receive nothing at all without any message."
        )
    if not template.get("lidar"):
        raise ValueError(
            "Template without a 'lidar' section -- without it the driver knows neither its ports nor its target frame."
        )

    driver = template["lidar"][0].setdefault("driver", {})
    driver["lidar_type"] = model.device_type
    ros = template["lidar"][0].setdefault("ros", {})
    ros["ros_frame_id"] = wiring.LIDAR_FRAME
    ros["ros_send_point_cloud_topic"] = wiring.in_namespace(namespace, wiring.points_topic())

    if pcap_path is None:
        template["common"]["msg_source"] = MSG_SOURCE_ONLINE
        for key in ("pcap_path", "pcap_repeat", "pcap_rate"):
            driver.pop(key, None)
    else:
        template["common"]["msg_source"] = MSG_SOURCE_PCAP
        driver["pcap_path"] = pcap_path
        driver["pcap_repeat"] = True
        driver["pcap_rate"] = PCAP_RATE

    return template


def write_resolved(model: LidarModel, *, namespace: str, pcap_path: str | None = None) -> Path:
    """Renders the template for ``model`` into a file of its own -- the path goes to ``config_path``.

    One file per call, never a shared name: two launches with different namespaces or recordings would otherwise
    overwrite each other's configuration, and a respawned driver would read the other one's.  The caller removes it.
    """
    template = yaml.safe_load(TEMPLATE_PATH.read_text(encoding="utf-8"))
    resolved = render(template, model, namespace=namespace, pcap_path=pcap_path)
    fd, path = tempfile.mkstemp(prefix=f"rslidar_{model.name}_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as out:
        yaml.safe_dump(resolved, out, sort_keys=False)
    return Path(path)
