"""Optional lane/semantic HUD composed inside the shared control deadline."""

from perception.cadence import RateLimitedWorkload
from perception.lane_path import extract_ego_path
from segmentation.postprocessing import overlay_mask
from visualisation.hud import draw_departure_overlay
from visualisation.lane_departure import LaneDepartureMonitor, lane_estimate_from_centerline


class ReleaseHudObserver:
    """Diagnostic models never supply depth masks, corrections or control targets.

    Model construction belongs to startup. Missing optional models can be recorded
    by the caller and this observer omitted. Runtime failures propagate to the
    control boundary, which disables the observer and preserves its error.
    """

    def __init__(self, lane, semantic=None, *, map_cte, sink, period_ticks=10):
        self.lane, self.semantic = lane, semantic
        self.map_cte, self.sink = map_cte, sink
        self.cadence = RateLimitedWorkload(period_ticks, max_age_ticks=period_ticks - 1)
        self.monitor = LaneDepartureMonitor()
        self.episode_id = None

    def __call__(self, frame, packet):
        if frame.episode_id != self.episode_id:
            self.cadence.reset()
            self.monitor.reset()
            self.episode_id = frame.episode_id

        def compute():
            path = extract_ego_path(self.lane.predict(frame.rgb))
            estimate = None if path is None else lane_estimate_from_centerline(
                path["centerline"], frame.calibration, frame_id=frame.frame_id,
                sim_time_s=frame.sim_time_s)
            mask = None if self.semantic is None else self.semantic.predict(frame.rgb)
            return estimate, mask

        result = self.cadence.step(frame.frame_id, compute)
        estimate, mask = result.value if result.valid else (None, None)
        report = self.monitor.update(estimate, self.map_cte(frame),
                                     now_sim_time_s=frame.sim_time_s, frame_id=frame.frame_id)
        # Semantic masks are displayed only on the original computed frame.
        image = overlay_mask(frame.rgb, mask) if mask is not None and result.age_ticks == 0 else frame.rgb
        image = draw_departure_overlay(image, report)
        record = dict(report=report.as_record(), frame_id=frame.frame_id,
                      episode_id=frame.episode_id, age_ticks=result.age_ticks,
                      computed=result.computed, compute_cost_s=result.cost_s,
                      control_authority=False, semantic_depth_masking=False)
        self.sink(image, record)
