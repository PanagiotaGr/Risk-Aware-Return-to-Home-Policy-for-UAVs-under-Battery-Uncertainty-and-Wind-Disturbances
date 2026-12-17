import xml.etree.ElementTree as ET

import pytest

from scripts.sitl.prepare_registered_rgbd import (
    TOPIC,
    add_ground_features,
    feature_layout,
    replace_camera,
)


def test_single_registered_sensor_uses_one_pixel_geometry():
    root = ET.fromstring(
        '<sdf><model><link name="camera_link">'
        '<sensor name="IMX214" type="camera"/>'
        '<sensor name="StereoOV7251" type="depth_camera"/>'
        "</link></model></sdf>"
    )
    sensors = replace_camera(root).findall("./model/link/sensor")
    assert len(sensors) == 1
    sensor = sensors[0]
    assert sensor.attrib["type"] == "rgbd_camera"
    assert sensor.findtext("topic") == TOPIC
    assert sensor.findtext("camera/image/width") == "640"
    assert sensor.findtext("camera/image/height") == "480"
    assert sensor.findtext("camera/camera_info_topic") == TOPIC + "/camera_info"


def test_reject_unrecognized_camera():
    with pytest.raises(ValueError):
        replace_camera(ET.fromstring('<sdf><model><link name="camera_link"/></model></sdf>'))


def test_ground_features_are_visual_only_and_reproducible():
    source = '<sdf><world name="default"/></sdf>'
    first = add_ground_features(ET.fromstring(source))
    second = add_ground_features(ET.fromstring(source))
    assert ET.tostring(first) == ET.tostring(second)
    assert first.find("./world/model/link/visual") is not None
    assert not first.findall(".//collision")


def test_inspection_site_is_original_visual_geometry_only():
    root = add_ground_features(ET.fromstring('<sdf><world name="default"/></sdf>'))
    site = root.find("./world/model[@name='inspection_site_visuals']")
    assert site is not None
    visuals = site.findall("./link/visual")
    assert len(visuals) > 40
    assert site.find("./link/visual[@name='landing_pad_inner']") is not None
    assert site.find("./link/visual[@name='hangar_west_walls']") is not None
    assert not site.findall(".//collision")


def test_feature_corridor_extends_beyond_mission_target():
    features = feature_layout()
    assert max(y for _, y, _ in features) >= 480
    assert any(0.1 < scale < 1 and abs(x) > 2 for x, _, scale in features)
    for north in range(0, 481, 10):
        assert any(abs(y - north) <= 2 and abs(x) <= 3 for x, y, _ in features)
