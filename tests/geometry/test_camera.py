import numpy as np
import pytest

from geometry import (
    CameraExtrinsics,
    CameraIntrinsics,
    EgoPose,
    RGBDFrame,
)


def make_intrinsics():
    return CameraIntrinsics(
        width_px=640,
        height_px=480,
        fx_px=320.0,
        fy_px=320.0,
        cx_px=320.0,
        cy_px=240.0,
    )


def make_extrinsics():
    return CameraExtrinsics(
        translation_m=np.array([1.5, 0.0, 2.4]),
        rotation_vehicle_from_camera=np.eye(3),
    )


def make_pose():
    return EgoPose(
        x_m=10.0,
        y_m=5.0,
        z_m=0.0,
        yaw_rad=0.2,
    )


def test_rgbd_frame_accepts_matching_shapes():
    intrinsics = make_intrinsics()

    frame = RGBDFrame(
        frame_id=10,
        simulation_time_s=1.0,
        rgb=np.zeros((480, 640, 3), dtype=np.uint8),
        depth_m=np.ones((480, 640), dtype=np.float32),
        intrinsics=intrinsics,
        extrinsics=make_extrinsics(),
        ego_pose=make_pose(),
    )

    assert frame.frame_id == 10


def test_rgbd_frame_rejects_mismatched_rgb_shape():
    intrinsics = make_intrinsics()

    with pytest.raises(ValueError):
        RGBDFrame(
            frame_id=10,
            simulation_time_s=1.0,
            rgb=np.zeros((100, 100, 3), dtype=np.uint8),
            depth_m=np.ones((480, 640), dtype=np.float32),
            intrinsics=intrinsics,
            extrinsics=make_extrinsics(),
            ego_pose=make_pose(),
        )


def test_rgbd_frame_rejects_mismatched_depth_shape():
    intrinsics = make_intrinsics()

    with pytest.raises(ValueError):
        RGBDFrame(
            frame_id=10,
            simulation_time_s=1.0,
            rgb=np.zeros((480, 640, 3), dtype=np.uint8),
            depth_m=np.ones((100, 100), dtype=np.float32),
            intrinsics=intrinsics,
            extrinsics=make_extrinsics(),
            ego_pose=make_pose(),
        )


def test_rgbd_frame_rejects_negative_depth():
    intrinsics = make_intrinsics()

    depth = np.ones((480, 640), dtype=np.float32)
    depth[0, 0] = -1.0

    with pytest.raises(ValueError):
        RGBDFrame(
            frame_id=10,
            simulation_time_s=1.0,
            rgb=np.zeros((480, 640, 3), dtype=np.uint8),
            depth_m=depth,
            intrinsics=intrinsics,
            extrinsics=make_extrinsics(),
            ego_pose=make_pose(),
        )


def test_camera_extrinsics_reject_invalid_shapes():
    with pytest.raises(ValueError):
        CameraExtrinsics(
            translation_m=np.array([1.0, 2.0]),
            rotation_vehicle_from_camera=np.eye(3),
        )