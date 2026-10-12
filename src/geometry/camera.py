from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole camera intrinsics in pixel units."""

    width_px: int
    height_px: int
    fx_px: float
    fy_px: float
    cx_px: float
    cy_px: float

    def __post_init__(self) -> None:
        if self.width_px <= 0:
            raise ValueError("width_px must be positive")

        if self.height_px <= 0:
            raise ValueError("height_px must be positive")

        for name in ("fx_px", "fy_px"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")


@dataclass(frozen=True)
class CameraExtrinsics:
    """Rigid camera pose relative to the vehicle frame."""

    translation_m: np.ndarray
    rotation_vehicle_from_camera: np.ndarray

    def __post_init__(self) -> None:
        translation = np.asarray(self.translation_m, dtype=float)
        rotation = np.asarray(
            self.rotation_vehicle_from_camera,
            dtype=float,
        )

        if translation.shape != (3,):
            raise ValueError("translation_m must have shape (3,)")

        if rotation.shape != (3, 3):
            raise ValueError(
                "rotation_vehicle_from_camera must have shape (3, 3)"
            )

        if not np.all(np.isfinite(translation)):
            raise ValueError("translation_m must contain finite values")

        if not np.all(np.isfinite(rotation)):
            raise ValueError(
                "rotation_vehicle_from_camera must contain finite values"
            )


@dataclass(frozen=True)
class EgoPose:
    """Vehicle pose captured at the same frame as the sensors."""

    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float
    pitch_rad: float = 0.0
    roll_rad: float = 0.0


@dataclass(frozen=True)
class RGBDFrame:
    """Aligned RGB-D observation from one sensor frame."""

    frame_id: int
    simulation_time_s: float
    rgb: np.ndarray
    depth_m: np.ndarray
    intrinsics: CameraIntrinsics
    extrinsics: CameraExtrinsics
    ego_pose: EgoPose

    def __post_init__(self) -> None:
        if self.frame_id < 0:
            raise ValueError("frame_id must be nonnegative")

        if self.simulation_time_s < 0:
            raise ValueError("simulation_time_s must be nonnegative")

        rgb = np.asarray(self.rgb)
        depth = np.asarray(self.depth_m)

        expected_rgb_shape = (
            self.intrinsics.height_px,
            self.intrinsics.width_px,
            3,
        )
        expected_depth_shape = (
            self.intrinsics.height_px,
            self.intrinsics.width_px,
        )

        if rgb.shape != expected_rgb_shape:
            raise ValueError(
                f"rgb must have shape {expected_rgb_shape}"
            )

        if depth.shape != expected_depth_shape:
            raise ValueError(
                f"depth_m must have shape {expected_depth_shape}"
            )

        if not np.issubdtype(depth.dtype, np.floating):
            raise TypeError("depth_m must use a floating-point dtype")

        if np.any(depth < 0):
            raise ValueError("depth_m must not contain negative values")