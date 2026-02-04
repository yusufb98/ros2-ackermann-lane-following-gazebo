from __future__ import annotations
from typing import Optional

import math

import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import qos_profile_sensor_data

from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import Image
from std_msgs.msg import String


def _coerce_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        v = value.strip().lower()
        if v in ('1', 'true', 't', 'yes', 'y', 'on'):
            return True
        if v in ('0', 'false', 'f', 'no', 'n', 'off', ''):
            return False
    return bool(value)


class LaneFollower(Node):
    def __init__(self) -> None:
        super().__init__('lane_follower')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('output_topic', '/controller/lane_cmd')
        self.declare_parameter('target_speed', 0.8)
        self.declare_parameter('max_steering_angle', 0.6)
        self.declare_parameter('kp_steering', 0.5)
        # Controller selection:
        # - 'p':    steer = kp * lateral_offset
        # - 'stanley': steer = heading_k * heading_err + atan(stanley_k * offset / (v + softening))
        self.declare_parameter('controller', 'p')
        self.declare_parameter('stanley_k', 1.2)
        self.declare_parameter('stanley_softening', 0.20)
        self.declare_parameter('heading_k', 1.0)
        self.declare_parameter('use_heading', True)
        self.declare_parameter('heading_alpha', 0.35)
        # Heading estimation uses two mask bands (fractions of ROI height).
        self.declare_parameter('heading_band_top_frac', 0.20)
        self.declare_parameter('heading_band_bottom_frac', 0.80)
        self.declare_parameter('heading_band_height_frac', 0.18)
        # Steering sign: for typical Ackermann conventions (+steer = left),
        # the correct sign is usually -1.0 (image offset right => steer right).
        self.declare_parameter('steering_sign', -1.0)
        self.declare_parameter('expected_lane_width_px', 320.0)
        self.declare_parameter('steer_alpha', 0.35)
        self.declare_parameter('deadband', 0.02)
        self.declare_parameter('min_white_pixels', 200)
        self.declare_parameter('frame_id', 'base_link')

        # White lane marking detection (HSV threshold)
        self.declare_parameter('white_v_min', 200)
        self.declare_parameter('white_s_max', 80)
        self.declare_parameter('mask_open_ksize', 3)

        # Fallback segmentation when HSV mask is saturated (e.g., bright road surface).
        self.declare_parameter('use_tophat_fallback', True)
        self.declare_parameter('tophat_ksize', 21)
        self.declare_parameter('tophat_thresh', 25)
        self.declare_parameter('mask_saturation_frac', 0.85)

        # Region-of-interest (ROI) tuning.
        self.declare_parameter('roi_y_start', 0.50)  # bottom portion of the image
        self.declare_parameter('roi_x_margin_frac', 0.02)  # ignore extreme left/right edges

        # Robustness: ignore single-frame outliers.
        self.declare_parameter('max_lane_center_jump_px', 140.0)
        self.declare_parameter('peak_max_count', 7)
        self.declare_parameter('peak_width_min_frac', 0.40)
        self.declare_parameter('peak_width_max_frac', 1.60)
        self.declare_parameter('peaks_span_center_min_frac', 0.10)

        # Debug
        self.declare_parameter('debug', False)
        self.declare_parameter('debug_period_sec', 0.5)

        # Optional speed reduction when steering hard (helps in curves).
        self.declare_parameter('min_speed', 0.5)
        self.declare_parameter('speed_steer_scale', 0.6)

        # Limit steering rate (rad/s) to avoid sudden corrections that can push
        # the car out of the lane when perception is noisy.
        self.declare_parameter('max_steer_rate_rad_s', 2.0)

        # When the lane is lost (hold/recovery), slow down and apply a gentle search steer.
        self.declare_parameter('recovery_speed', 0.18)
        self.declare_parameter('recovery_steer_base', 0.18)
        self.declare_parameter('recovery_osc_period_frames', 22)

        # Multi-lane support: if the world has 3 lines (left boundary,
        # center divider, right boundary),
        # choose which lane center to follow.
        self.declare_parameter('desired_lane_topic', '/lane/desired_lane')
        self.declare_parameter('default_lane', 'right')  # 'left' | 'right' | 'center'
        self.declare_parameter('peak_min_separation_px', 60)
        self.declare_parameter('peak_min_fraction', 0.20)

        # Lane-change tuning. Keep these gentle for stability.
        # These are applied as a normalized image offset (roughly -1..+1).
        self.declare_parameter('lane_change_offset_left', -0.08)
        self.declare_parameter('lane_change_offset_right', 0.0)
        # Ramp time to reach the target lane-change offset.
        self.declare_parameter('lane_change_ramp_sec', 1.0)
        # When two lane boundaries are visible, shift the target lane center by a
        # fraction of the estimated lane width.
        self.declare_parameter('lane_center_shift_frac', 0.25)
        # When only 2 peaks are visible (typically divider + one boundary), a
        # lane change often requires shifting by about half a lane width.
        self.declare_parameter('two_peak_lane_change_shift_frac', 0.52)
        # Reduce speed during lane change (multiplier in (0,1]).
        self.declare_parameter('lane_change_speed_scale', 0.85)

        # When a lane change is requested, keep applying the lane-change offset
        # for a short time even if vision is temporarily lost (hold mode).
        # This prevents getting stuck behind an obstacle with LIDAR speed cap.
        self.declare_parameter('lane_change_commit_sec', 1.2)

        image_topic = str(self.get_parameter('image_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)

        self._target_speed = float(self.get_parameter('target_speed').value)
        self._max_steer = float(self.get_parameter('max_steering_angle').value)
        self._kp = float(self.get_parameter('kp_steering').value)
        self._controller = str(self.get_parameter('controller').value).strip().lower() or 'p'
        if self._controller not in ('p', 'stanley'):
            self._controller = 'p'
        self._stanley_k = float(self.get_parameter('stanley_k').value)
        self._stanley_softening = float(self.get_parameter('stanley_softening').value)
        self._heading_k = float(self.get_parameter('heading_k').value)
        self._use_heading = _coerce_bool(self.get_parameter('use_heading').value)
        self._heading_alpha = float(self.get_parameter('heading_alpha').value)
        self._heading_band_top_frac = float(self.get_parameter('heading_band_top_frac').value)
        self._heading_band_bottom_frac = float(
            self.get_parameter('heading_band_bottom_frac').value
        )
        self._heading_band_height_frac = float(
            self.get_parameter('heading_band_height_frac').value
        )
        self._steer_sign = float(self.get_parameter('steering_sign').value)
        self._lane_width_px = float(self.get_parameter('expected_lane_width_px').value)
        self._alpha = float(self.get_parameter('steer_alpha').value)
        self._deadband = float(self.get_parameter('deadband').value)
        self._min_white = int(self.get_parameter('min_white_pixels').value)
        self._frame_id = str(self.get_parameter('frame_id').value)

        self._white_v_min = int(self.get_parameter('white_v_min').value)
        self._white_s_max = int(self.get_parameter('white_s_max').value)
        self._mask_open_ksize = int(self.get_parameter('mask_open_ksize').value)

        self._use_tophat_fallback = _coerce_bool(
            self.get_parameter('use_tophat_fallback').value
        )
        self._tophat_ksize = int(self.get_parameter('tophat_ksize').value)
        self._tophat_thresh = int(self.get_parameter('tophat_thresh').value)
        self._mask_saturation_frac = float(self.get_parameter('mask_saturation_frac').value)

        self._roi_y_start = float(self.get_parameter('roi_y_start').value)
        self._roi_x_margin_frac = float(self.get_parameter('roi_x_margin_frac').value)
        self._max_lane_center_jump_px = float(self.get_parameter('max_lane_center_jump_px').value)
        self._peak_max_count = int(self.get_parameter('peak_max_count').value)
        self._peak_w_min_frac = float(self.get_parameter('peak_width_min_frac').value)
        self._peak_w_max_frac = float(self.get_parameter('peak_width_max_frac').value)
        self._peaks_span_center_min_frac = float(
            self.get_parameter('peaks_span_center_min_frac').value
        )

        self._debug = _coerce_bool(self.get_parameter('debug').value)
        self._debug_period_sec = float(self.get_parameter('debug_period_sec').value)
        self._last_debug_t = 0.0

        self._min_speed = float(self.get_parameter('min_speed').value)
        self._speed_steer_scale = float(self.get_parameter('speed_steer_scale').value)

        self._max_steer_rate = float(self.get_parameter('max_steer_rate_rad_s').value)

        self._recovery_speed = float(self.get_parameter('recovery_speed').value)
        self._recovery_steer_base = float(self.get_parameter('recovery_steer_base').value)
        self._recovery_osc_frames = int(self.get_parameter('recovery_osc_period_frames').value)

        self._desired_lane = (
            str(self.get_parameter('default_lane').value).strip().lower() or 'right'
        )
        if self._desired_lane not in ('left', 'right', 'center'):
            self._desired_lane = 'right'
        self._peak_sep_px = int(self.get_parameter('peak_min_separation_px').value)
        self._peak_min_frac = float(self.get_parameter('peak_min_fraction').value)

        self._lane_change_offset_left = float(
            self.get_parameter('lane_change_offset_left').value
        )
        self._lane_change_offset_right = float(
            self.get_parameter('lane_change_offset_right').value
        )
        self._lane_change_ramp_sec = float(self.get_parameter('lane_change_ramp_sec').value)
        self._lane_center_shift_frac = float(self.get_parameter('lane_center_shift_frac').value)
        self._two_peak_shift_frac = float(
            self.get_parameter('two_peak_lane_change_shift_frac').value
        )
        self._lane_change_speed_scale = float(
            self.get_parameter('lane_change_speed_scale').value
        )
        self._lane_change_commit_sec = float(
            self.get_parameter('lane_change_commit_sec').value
        )

        self._last_steer = 0.0
        self._last_control_t = 0.0
        self._last_lane_center_x: Optional[float] = None
        self._last_lane_width_px = float(self._lane_width_px)
        self._last_triplet: Optional[tuple[float, float, float]] = None
        self._hold_count = 0  # Count consecutive hold frames
        self._max_hold_before_center = 5  # After this many holds, drift to center
        self._last_peak_side: Optional[str] = None  # 'left', 'right', or 'both'
        self._recovery_steer = 0.0  # Steer to apply during extended hold/recovery

        # Smooth lane-change offset so we don't step the steering.
        self._lane_change_offset_current = 0.0
        self._lane_change_offset_target = 0.0
        self._lane_change_last_t = 0.0
        self._lane_change_commit_until = 0.0

        self._last_heading_err = 0.0

        self._publisher = self.create_publisher(AckermannDriveStamped, output_topic, 10)
        self._subscription = self.create_subscription(
            Image, image_topic, self._on_image, qos_profile_sensor_data
        )

        desired_lane_topic = str(self.get_parameter('desired_lane_topic').value)
        self._sub_lane = self.create_subscription(
            String, desired_lane_topic, self._on_desired_lane, 10
        )

        self.get_logger().info(
            f'lane_follower started: {image_topic} -> {output_topic} '
            f'(listening to {desired_lane_topic})'
        )

    def _on_desired_lane(self, msg: String) -> None:
        lane = (msg.data or '').strip().lower()
        if lane in ('left', 'right', 'center'):
            if lane != self._desired_lane:
                self.get_logger().info(f'Switching lane: {self._desired_lane} -> {lane}')
                # Commit lane change briefly to survive short perception dropouts.
                now = self._now_sec()
                commit = max(0.0, float(self._lane_change_commit_sec))
                self._lane_change_commit_until = now + commit
            self._desired_lane = lane

    def _now_sec(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _limit_steer_rate(self, steer: float) -> float:
        now = self._now_sec()
        if self._last_control_t <= 0.0:
            self._last_control_t = now
            return float(steer)

        dt = max(0.0, min(0.25, now - float(self._last_control_t)))
        self._last_control_t = now

        rate = max(0.0, float(self._max_steer_rate))
        if rate <= 1e-6 or dt <= 1e-6:
            return float(steer)

        max_delta = rate * dt
        delta = float(steer) - float(self._last_steer)
        if abs(delta) > max_delta:
            return float(self._last_steer) + self._clamp(delta, -max_delta, max_delta)
        return float(steer)

    def _update_lane_change_offset(self, active: bool) -> float:
        """Return a ramped lane-change offset."""
        # Only apply lane-change offset when perception is active (not hold).
        # When we are blind, bias toward straight recovery.
        if not active:
            self._lane_change_offset_target = 0.0
        else:
            if self._desired_lane == 'left':
                self._lane_change_offset_target = float(self._lane_change_offset_left)
            elif self._desired_lane == 'right':
                # Avoid a constant bias that can pull us off the road.
                # Returning to the right lane is handled by the lane center estimate.
                self._lane_change_offset_target = float(self._lane_change_offset_right)
            else:
                self._lane_change_offset_target = 0.0

        now = self._now_sec()
        if self._lane_change_last_t <= 0.0:
            self._lane_change_last_t = now
            self._lane_change_offset_current = float(self._lane_change_offset_target)
            return float(self._lane_change_offset_current)

        dt = max(0.0, min(0.25, now - float(self._lane_change_last_t)))
        self._lane_change_last_t = now

        ramp = max(0.0, float(self._lane_change_ramp_sec))
        if ramp <= 1e-3:
            self._lane_change_offset_current = float(self._lane_change_offset_target)
        else:
            a = min(1.0, dt / ramp)
            self._lane_change_offset_current = (
                (1.0 - a) * float(self._lane_change_offset_current)
                + a * float(self._lane_change_offset_target)
            )
        return float(self._lane_change_offset_current)

    def _pick_line_peaks(self, binary_img, max_peaks: int, min_sep_px: int, min_fraction: float):
        import numpy as np

        col = np.sum(binary_img > 0, axis=0).astype(np.float32)
        if col.size == 0:
            return []

        # Smooth to merge thick stripes / noise.
        win = max(9, int(0.03 * float(col.size)))
        if win % 2 == 0:
            win += 1
        kernel = np.ones((win,), dtype=np.float32) / float(win)
        col_s = np.convolve(col, kernel, mode='same')

        m = float(np.max(col_s)) if col_s.size else 0.0
        if m <= 1e-6:
            return []
        min_val = m * float(min_fraction)

        order = np.argsort(col_s)[::-1]
        peaks = []
        for idx in order:
            if float(col_s[idx]) < min_val:
                break
            if all(abs(int(idx) - int(p)) >= int(min_sep_px) for p in peaks):
                peaks.append(int(idx))
                if len(peaks) >= int(max_peaks):
                    break

        peaks.sort()
        return peaks

    def _choose_best_triplet(
        self,
        peaks: list[int],
        img_w: int,
        expected_adjacent_width_px: float,
        margin_px: int,
        last_lane_center_x: Optional[float],
        desired_lane: str,
    ) -> Optional[tuple[float, float, float]]:
        """Pick the most plausible (left, divider, right) triplet from candidates."""
        if len(peaks) < 3:
            return None

        w = float(img_w)
        img_c = 0.5 * w
        span_margin = max(5.0, float(self._peaks_span_center_min_frac) * w)
        exp = max(1.0, float(expected_adjacent_width_px))
        min_w = float(self._peak_w_min_frac) * exp
        max_w = float(self._peak_w_max_frac) * exp

        best = None
        best_score = float('inf')

        for i in range(0, len(peaks) - 2):
            for j in range(i + 1, len(peaks) - 1):
                for k in range(j + 1, len(peaks)):
                    p0, p1, p2 = float(peaks[i]), float(peaks[j]), float(peaks[k])
                    d1 = p1 - p0
                    d2 = p2 - p1
                    if d1 <= 1.0 or d2 <= 1.0:
                        continue
                    if not (min_w <= d1 <= max_w and min_w <= d2 <= max_w):
                        continue

                    # Reject triplets that don't span around the image center unless we have
                    # history.
                    if last_lane_center_x is None:
                        if not (p0 <= (img_c - span_margin) and p2 >= (img_c + span_margin)):
                            continue

                    # Base score: match expected widths and symmetry.
                    score = abs(d1 - exp) + abs(d2 - exp) + 0.5 * abs(d1 - d2)

                    # Prefer triplets away from image margins.
                    if p0 < float(margin_px) or p2 > (w - 1.0 - float(margin_px)):
                        score += 5.0 * exp

                    # Prefer continuity with last chosen lane center.
                    if last_lane_center_x is not None:
                        if desired_lane == 'left':
                            lane_center_x = 0.5 * (p0 + p1)
                        elif desired_lane == 'right':
                            lane_center_x = 0.5 * (p1 + p2)
                        else:
                            lane_center_x = 0.5 * (p0 + p2)
                        score += 0.25 * abs(lane_center_x - float(last_lane_center_x))

                    if score < best_score:
                        best_score = score
                        best = (p0, p1, p2)

        return best

    def _cluster_peaks_to_triplet(
        self,
        peaks: list[int],
        img_w: int,
        margin_px: int,
        last_triplet: Optional[tuple[float, float, float]],
    ) -> Optional[tuple[float, float, float]]:
        import numpy as np

        if len(peaks) < 3:
            return None

        w = float(img_w)
        pts = np.array([float(p) for p in peaks], dtype=np.float32)
        pts = pts[(pts >= float(margin_px)) & (pts <= (w - 1.0 - float(margin_px)))]
        if pts.size < 3:
            return None

        if last_triplet is not None:
            centers = np.array(
                [
                    float(last_triplet[0]),
                    float(last_triplet[1]),
                    float(last_triplet[2]),
                ],
                dtype=np.float32,
            )
        else:
            centers = np.array([0.20 * w, 0.50 * w, 0.80 * w], dtype=np.float32)

        for _ in range(10):
            d = np.abs(pts[:, None] - centers[None, :])
            labels = np.argmin(d, axis=1)
            new_centers = centers.copy()
            for k in range(3):
                cluster = pts[labels == k]
                if cluster.size > 0:
                    new_centers[k] = float(np.mean(cluster))
                else:
                    # Re-seed empty cluster to a far point.
                    min_d = np.min(d, axis=1)
                    new_centers[k] = float(pts[int(np.argmax(min_d))])

            if float(np.max(np.abs(new_centers - centers))) < 1.0:
                centers = new_centers
                break
            centers = new_centers

        centers = np.sort(centers)
        if centers[1] - centers[0] < 1.0 or centers[2] - centers[1] < 1.0:
            return None
        return (float(centers[0]), float(centers[1]), float(centers[2]))

    def _clamp(self, v: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, v))

    def _lane_center_from_peaks(
        self,
        *,
        peaks: list[int],
        img_w: int,
        lane_width_px: float,
        margin_px: int,
    ) -> Optional[float]:
        if not peaks:
            return None

        w = float(img_w)
        img_c = 0.5 * w
        span_margin = max(5.0, float(self._peaks_span_center_min_frac) * w)

        # Try to reconstruct a stable triplet first.
        triplet = None
        if len(peaks) > 3:
            triplet = self._cluster_peaks_to_triplet(
                peaks=peaks,
                img_w=img_w,
                margin_px=margin_px,
                last_triplet=self._last_triplet,
            )

        if triplet is None and len(peaks) >= 3:
            triplet = self._choose_best_triplet(
                peaks=peaks,
                img_w=img_w,
                expected_adjacent_width_px=lane_width_px,
                margin_px=margin_px,
                last_lane_center_x=self._last_lane_center_x,
                desired_lane=self._desired_lane,
            )

        if triplet is not None:
            left_x, center_x, right_x = float(triplet[0]), float(triplet[1]), float(triplet[2])
            if (
                (left_x > (img_c + span_margin))
                or (right_x < (img_c - span_margin))
            ):
                # One-sided triplet isn't useful for heading.
                return None
            # Optionally bias within the selected lane away from the divider.
            # This helps avoid "riding" the middle line and gives more clearance
            # during overtakes.
            frac = self._clamp(float(self._lane_center_shift_frac), 0.0, 0.60)
            if self._desired_lane == 'left':
                lane_w = max(1.0, center_x - left_x)
                base = 0.5 * (left_x + center_x)
                return base - 0.5 * frac * lane_w
            if self._desired_lane == 'right':
                lane_w = max(1.0, right_x - center_x)
                base = 0.5 * (center_x + right_x)
                return base + 0.5 * frac * lane_w
            return 0.5 * (left_x + right_x)

        if len(peaks) == 2:
            p0, p1 = float(peaks[0]), float(peaks[1])
            base_center = 0.5 * (p0 + p1)
            sep = abs(p1 - p0)
            avg_peak = (p0 + p1) / 2.0
            # If the separation is very wide compared to the expected lane width,
            # we're likely seeing the two OUTER boundaries (missing the divider).
            # In that case, infer the desired lane center as a fraction of the span.
            if sep > 1.6 * float(lane_width_px):
                if self._desired_lane == 'left':
                    return p0 + 0.25 * sep
                if self._desired_lane == 'right':
                    return p0 + 0.75 * sep
                return p0 + 0.50 * sep
            frac = self._clamp(float(self._two_peak_shift_frac), 0.0, 0.80)
            if self._desired_lane == 'left' and avg_peak > 0.55 * w:
                return base_center - float(frac) * sep
            if self._desired_lane == 'right' and avg_peak < 0.45 * w:
                return base_center + float(frac) * sep
            return base_center

        if len(peaks) == 1:
            p = float(peaks[0])
            if p < 0.5 * w:
                return p + 0.5 * float(lane_width_px)
            return p - 0.5 * float(lane_width_px)

        return None

    def _estimate_heading_error_rad(
        self,
        *,
        mask,
        lane_center_x_near: float,
        lane_width_px: float,
        margin_px: int,
        min_sep: int,
    ) -> float:
        """
        Estimate lane heading error from two mask bands.

        Returns a signed angle in radians where positive means the lane center
        moves to the right in the distance (image x increases toward the far band).
        """
        mh, mw = mask.shape[:2]
        if mh < 10 or mw < 10:
            return 0.0

        top_c = self._clamp(float(self._heading_band_top_frac), 0.05, 0.60)
        bot_c = self._clamp(float(self._heading_band_bottom_frac), 0.40, 0.95)
        if bot_c <= top_c:
            bot_c = min(0.95, top_c + 0.35)
        band_h = self._clamp(float(self._heading_band_height_frac), 0.08, 0.40)

        def _band_slice(center_frac: float):
            cy = int(center_frac * float(mh))
            hh = int(0.5 * band_h * float(mh))
            y0 = max(0, cy - hh)
            y1 = min(mh, cy + hh)
            if y1 <= y0:
                y1 = min(mh, y0 + 1)
            return y0, y1, cy

        y0_t, y1_t, y_t = _band_slice(top_c)
        y0_b, y1_b, y_b = _band_slice(bot_c)
        if (y1_t - y0_t) < 2 or (y1_b - y0_b) < 2:
            return 0.0

        top = mask[y0_t:y1_t, :]
        bot = mask[y0_b:y1_b, :]

        peaks_top = self._pick_line_peaks(
            top,
            max_peaks=max(3, int(self._peak_max_count)),
            min_sep_px=min_sep,
            min_fraction=self._peak_min_frac,
        )
        peaks_bot = self._pick_line_peaks(
            bot,
            max_peaks=max(3, int(self._peak_max_count)),
            min_sep_px=min_sep,
            min_fraction=self._peak_min_frac,
        )

        # If we cannot detect reliably in the far band, don't inject heading noise.
        far_center = self._lane_center_from_peaks(
            peaks=peaks_top, img_w=mw, lane_width_px=lane_width_px, margin_px=margin_px
        )
        near_center = self._lane_center_from_peaks(
            peaks=peaks_bot, img_w=mw, lane_width_px=lane_width_px, margin_px=margin_px
        )
        if far_center is None:
            return 0.0

        # Prefer the bottom-band estimate when available; fall back to the main estimate.
        near_x = float(near_center) if near_center is not None else float(lane_center_x_near)
        dx = float(far_center) - float(near_x)
        dy = float(max(1.0, (y_b - y_t)))
        ang = math.atan2(dx, dy)

        # Clamp to avoid rare outliers creating large steering impulses.
        return float(self._clamp(ang, -0.60, 0.60))

    def _on_image(self, msg: Image) -> None:
        try:
            from cv_bridge import CvBridge
            import cv2
            import numpy as np
        except Exception as e:
            self.get_logger().error(f'cv_bridge/OpenCV not available: {e}')
            return

        bridge = CvBridge()
        frame = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        h, w = frame.shape[:2]

        roi_y0 = int(max(0.0, min(0.95, float(self._roi_y_start))) * float(h))
        roi = frame[roi_y0:h, 0:w]

        # Detect only the white lane markings (more robust than Otsu in worlds
        # where the ground plane is bright).
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        v_min = int(max(0, min(255, self._white_v_min)))
        s_max = int(max(0, min(255, self._white_s_max)))
        mask = cv2.inRange(hsv, (0, 0, v_min), (180, s_max, 255))

        k = int(self._mask_open_ksize)
        if k >= 3:
            if k % 2 == 0:
                k += 1
            kernel = np.ones((k, k), dtype=np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        seg_mode = 'hsv'

        white_px = int(np.count_nonzero(mask))
        insufficient_white = white_px < self._min_white

        # If HSV mask is saturated (often happens with bright / low-saturation road surfaces),
        # switch to a tophat-based detector that favors thin bright structures.
        sat_frac = float(white_px) / float(mask.size) if mask.size > 0 else 0.0
        if self._use_tophat_fallback and sat_frac >= float(self._mask_saturation_frac):
            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
            k_th = int(self._tophat_ksize)
            if k_th < 3:
                k_th = 3
            if k_th % 2 == 0:
                k_th += 1
            th_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k_th, k_th))
            top = cv2.morphologyEx(gray, cv2.MORPH_TOPHAT, th_kernel)
            thr = int(max(1, min(255, int(self._tophat_thresh))))
            mask = (top > thr).astype(np.uint8) * 255
            seg_mode = 'tophat'

            k2 = int(self._mask_open_ksize)
            if k2 >= 3:
                if k2 % 2 == 0:
                    k2 += 1
                kernel2 = np.ones((k2, k2), dtype=np.uint8)
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel2)

            white_px = int(np.count_nonzero(mask))
            insufficient_white = white_px < self._min_white

        # Ignore extreme left/right edges where road borders / artifacts often dominate.
        margin_px = int(max(0.0, min(0.25, float(self._roi_x_margin_frac))) * float(w))
        if margin_px > 0:
            mask[:, :margin_px] = 0
            mask[:, (w - margin_px):w] = 0

        # Clamp lane width to something plausible for the current image.
        lane_width_px = float(
            self._last_lane_width_px
            if self._last_lane_width_px > 1e-3
            else self._lane_width_px
        )
        lane_width_px = max(0.10 * float(w), min(0.90 * float(w), lane_width_px))

        min_sep = max(20, min(int(0.25 * float(w)), int(self._peak_sep_px)))

        # If insufficient white pixels, use last known center or image center
        img_c = 0.5 * float(w)
        span_margin = max(5.0, float(self._peaks_span_center_min_frac) * float(w))

        if insufficient_white:
            if self._last_lane_center_x is not None:
                lane_center_x = float(self._last_lane_center_x)
            else:
                lane_center_x = img_c
            chosen_mode = 'no_white'
            peaks = []
            update_width = False
            held_center = True
        else:
            peaks = self._pick_line_peaks(
                mask,
                max_peaks=max(3, int(self._peak_max_count)),
                min_sep_px=min_sep,
                min_fraction=self._peak_min_frac,
            )
            chosen_mode = 'none'
            update_width = False
            held_center = False

        if not insufficient_white and len(peaks) >= 3:
            triplet = None
            if len(peaks) > 3:
                triplet = self._cluster_peaks_to_triplet(
                    peaks=peaks,
                    img_w=w,
                    margin_px=margin_px,
                    last_triplet=self._last_triplet,
                )
                if triplet is not None:
                    chosen_mode = '3cluster'

            if triplet is None:
                triplet = self._choose_best_triplet(
                    peaks=peaks,
                    img_w=w,
                    expected_adjacent_width_px=lane_width_px,
                    margin_px=margin_px,
                    last_lane_center_x=self._last_lane_center_x,
                    desired_lane=self._desired_lane,
                )
                if triplet is not None:
                    chosen_mode = '3peaks'

            # Sanity: if we cannot get a triplet that spans around the image center,
            # treat this frame as unreliable.
            if triplet is None:
                if (
                    (float(peaks[0]) > (img_c + span_margin))
                    or (float(peaks[-1]) < (img_c - span_margin))
                ):
                    if self._last_lane_center_x is not None:
                        lane_center_x = float(self._last_lane_center_x)
                        chosen_mode = '3peaks_hold'
                        held_center = True
                    else:
                        lane_center_x = img_c  # Default to center
                        chosen_mode = '3peaks_default'
                        held_center = True

            if triplet is not None:
                if (
                    (float(triplet[0]) > (img_c + span_margin))
                    or (float(triplet[2]) < (img_c - span_margin))
                ):
                    # Prefer last triplet/center over a one-sided triplet.
                    if self._last_triplet is not None and self._last_lane_center_x is not None:
                        lane_center_x = float(self._last_lane_center_x)
                        chosen_mode = f'{chosen_mode}_hold'
                        triplet = None
                        held_center = True
                    elif self._last_lane_center_x is not None:
                        lane_center_x = float(self._last_lane_center_x)
                        chosen_mode = f'{chosen_mode}_hold'
                        triplet = None
                        held_center = True
                    else:
                        triplet = None

            if triplet is None:
                # If we reached here without a usable triplet, use default
                if self._last_lane_center_x is not None:
                    lane_center_x = float(self._last_lane_center_x)
                    chosen_mode = f'{chosen_mode}_hold'
                    held_center = True
                else:
                    lane_center_x = img_c  # Default to center
                    chosen_mode = f'{chosen_mode}_default'
                    held_center = True
            else:
                left_x, center_x, right_x = float(triplet[0]), float(triplet[1]), float(triplet[2])
                self._last_triplet = (float(left_x), float(center_x), float(right_x))
                # Track peak side for recovery - triplet spans image, so we have 'both'
                # sides visible.
                self._last_peak_side = 'both'
                self._hold_count = 0
                self._recovery_steer = 0.0

            if not held_center:
                if self._desired_lane == 'left':
                    a, b = left_x, center_x
                    lane_width_px = abs(center_x - left_x)
                    update_width = True
                elif self._desired_lane == 'right':
                    a, b = center_x, right_x
                    lane_width_px = abs(right_x - center_x)
                    update_width = True
                else:
                    a, b = left_x, right_x
                    lane_width_px = 0.5 * abs(right_x - left_x)
                    update_width = True

                lane_center_x = 0.5 * (a + b)

                # Bias within the selected lane away from the divider.
                # This helps avoid riding the middle line and improves clearance
                # when passing obstacles.
                frac = self._clamp(float(self._lane_center_shift_frac), 0.0, 0.60)
                if frac > 1e-6:
                    lane_w = max(1.0, abs(b - a))
                    if self._desired_lane == 'left':
                        lane_center_x = lane_center_x - 0.5 * frac * lane_w
                    elif self._desired_lane == 'right':
                        lane_center_x = lane_center_x + 0.5 * frac * lane_w
        elif len(peaks) == 2:
            chosen_mode = '2peaks'
            p0, p1 = float(peaks[0]), float(peaks[1])  # p0 < p1 (sorted)
            sep = abs(p1 - p0)

            # Track which side we see peaks (for recovery steering)
            avg_peak = (p0 + p1) / 2.0
            if avg_peak < 0.4 * float(w):
                self._last_peak_side = 'left'
            elif avg_peak > 0.6 * float(w):
                self._last_peak_side = 'right'
            else:
                self._last_peak_side = 'both'

            # If both peaks are on the same side, they are unlikely to be (divider + boundary).
            both_on_left = (max(p0, p1) < (img_c - span_margin))
            both_on_right = (min(p0, p1) > (img_c + span_margin))

            if both_on_left or both_on_right:
                # Both peaks on one side - steer towards image center
                if both_on_left:
                    # Peaks on left side - steer right towards center
                    # Aim towards image center but with some smoothing
                    lane_center_x = img_c * 0.8 + max(p0, p1) * 0.2
                    chosen_mode = '2peaks_left_edge'
                    # If the desired lane is on the OTHER side, add an extra
                    # lane-width shift so we actually perform a lane change
                    # even when the visible markings are one-sided.
                    if self._desired_lane == 'right':
                        frac = self._clamp(float(self._two_peak_shift_frac), 0.0, 0.80)
                        lane_center_x = lane_center_x + float(frac) * float(lane_width_px)
                        chosen_mode = '2peaks_left_edge_change'
                else:
                    # Peaks on right side - steer left towards center
                    lane_center_x = img_c * 0.8 + min(p0, p1) * 0.2
                    chosen_mode = '2peaks_right_edge'
                    if self._desired_lane == 'left':
                        frac = self._clamp(float(self._two_peak_shift_frac), 0.0, 0.80)
                        lane_center_x = lane_center_x - float(frac) * float(lane_width_px)
                        chosen_mode = '2peaks_right_edge_change'
            else:
                # Two visible lines: p0=left, p1=right
                # Normal center between two lines
                base_center = 0.5 * (p0 + p1)

                # If the separation is very wide compared to the expected lane width,
                # we're likely seeing the two OUTER boundaries (missing the divider).
                # Infer the desired lane center at 25%/50%/75% across the span.
                if sep > 1.6 * float(lane_width_px):
                    if self._desired_lane == 'left':
                        lane_center_x = p0 + 0.25 * sep
                        chosen_mode = '2peaks_outer_left'
                    elif self._desired_lane == 'right':
                        lane_center_x = p0 + 0.75 * sep
                        chosen_mode = '2peaks_outer_right'
                    else:
                        lane_center_x = p0 + 0.50 * sep
                        chosen_mode = '2peaks_outer_center'

                    lane_width_px = 0.5 * sep
                    update_width = True
                    self._hold_count = 0
                    self._recovery_steer = 0.0
                else:
                    if self._desired_lane == 'left':
                        # If the two peaks are mostly on the RIGHT side, we're likely in the
                        # right lane (divider + right boundary). To move to the left lane
                        # center, shift by ~half a lane width.
                        frac = self._clamp(float(self._two_peak_shift_frac), 0.0, 0.80)
                        if avg_peak > 0.55 * float(w):
                            lane_center_x = base_center - float(frac) * sep
                            chosen_mode = '2peaks_left_change'
                        else:
                            lane_center_x = base_center
                            chosen_mode = '2peaks_left_hold'
                    elif self._desired_lane == 'right':
                        # If the two peaks are mostly on the LEFT side, we're likely in the
                        # left lane (left boundary + divider). To move to the right lane
                        # center, shift by ~half a lane width.
                        frac = self._clamp(float(self._two_peak_shift_frac), 0.0, 0.80)
                        if avg_peak < 0.45 * float(w):
                            lane_center_x = base_center + float(frac) * sep
                            chosen_mode = '2peaks_right_change'
                        else:
                            lane_center_x = base_center
                            chosen_mode = '2peaks_right_hold'
                    else:
                        lane_center_x = base_center
                        chosen_mode = '2peaks_center'

                    lane_width_px = sep
                    update_width = True

            # Reset hold count on successful detection with 2 peaks
            self._hold_count = 0
            self._recovery_steer = 0.0
        elif len(peaks) == 1:
            chosen_mode = '1peak'
            p = float(peaks[0])

            # Track which side we last saw a peak
            if p < 0.5 * float(w):
                self._last_peak_side = 'left'
            else:
                self._last_peak_side = 'right'

            # A single peak very close to the margins is usually unreliable.
            edge_guard = float(max(10, margin_px))
            if (p <= edge_guard) or (p >= (float(w) - 1.0 - edge_guard)):
                if self._last_lane_center_x is not None:
                    lane_center_x = float(self._last_lane_center_x)
                    chosen_mode = '1peak_hold'
                else:
                    lane_center_x = img_c  # Default to center
                    chosen_mode = '1peak_default'
            else:
                if p < 0.5 * float(w):
                    lane_center_x = p + 0.5 * lane_width_px
                else:
                    lane_center_x = p - 0.5 * lane_width_px

                if self._last_lane_center_x is not None:
                    lane_center_x = (
                        0.7 * float(self._last_lane_center_x)
                        + 0.3 * float(lane_center_x)
                    )
            # Reset hold count on successful detection
            self._hold_count = 0
            self._recovery_steer = 0.0
        else:
            # No detection: keep last estimate but drift toward center over time
            self._hold_count += 1
            if self._last_lane_center_x is not None:
                # If we've been in hold mode too long, gradually drift toward image center
                if self._hold_count > self._max_hold_before_center:
                    # More aggressive drift: 20% toward center each frame
                    drift_rate = min(
                        0.5,
                        0.15
                        + 0.02
                        * (self._hold_count - self._max_hold_before_center),
                    )
                    lane_center_x = (
                        (1.0 - drift_rate) * float(self._last_lane_center_x)
                        + drift_rate * img_c
                    )
                    chosen_mode = 'hold_drift'

                    # After extended hold (15+ frames), apply recovery steering
                    # based on desired lane + last known peak side.
                    if self._hold_count > 15:
                        base = float(self._recovery_steer_base)
                        base = self._clamp(base, 0.0, 0.35)

                        # Bias search toward the desired lane direction, but keep it gentle.
                        # In practice, when we are completely blind, the priority is to
                        # reacquire markings first (not to keep forcing a lane change).
                        if self._desired_lane == 'left':
                            desired_bias = -0.5 * base
                        elif self._desired_lane == 'right':
                            desired_bias = 0.5 * base
                        else:
                            desired_bias = 0.0

                        # If we last saw peaks on one side, nudge TOWARD that side.
                        # Peaks on the right usually means we're left of the markings; steer right.
                        side_nudge = 0.0
                        if self._last_peak_side == 'right':
                            side_nudge = base
                        elif self._last_peak_side == 'left':
                            side_nudge = -base
                        elif self._last_peak_side == 'both':
                            side_nudge = 0.0

                        # Add a slow oscillation so we don't get stuck turning one way forever.
                        osc_frames = max(10, int(self._recovery_osc_frames))
                        phase = (float(self._hold_count) / float(osc_frames)) * 2.0 * math.pi
                        osc = 0.5 * base * math.sin(phase)

                        self._recovery_steer = self._clamp(
                            desired_bias + 0.8 * side_nudge + osc,
                            -0.35,
                            0.35,
                        )
                        chosen_mode = 'hold_recovery'
                else:
                    lane_center_x = float(self._last_lane_center_x)
                    chosen_mode = 'hold'
            else:
                lane_center_x = img_c
                chosen_mode = 'hold'

        # Limit how far the lane center can jump in one frame (outlier rejection).
        if self._last_lane_center_x is not None:
            max_jump = max(10.0, float(self._max_lane_center_jump_px))
            delta = float(lane_center_x) - float(self._last_lane_center_x)
            if abs(delta) > max_jump:
                lane_center_x = float(self._last_lane_center_x) + self._clamp(
                    delta, -max_jump, max_jump
                )
                chosen_mode = f'{chosen_mode}+clamp'

        lane_width_px = max(0.10 * float(w), min(0.90 * float(w), float(lane_width_px)))
        if update_width:
            self._last_lane_width_px = float(lane_width_px)

        # Only save lane_center_x if it's not too extreme (within 25%-75% of image width)
        # This prevents getting stuck with extreme values in hold mode
        min_save_x = 0.25 * float(w)
        max_save_x = 0.75 * float(w)
        if min_save_x <= lane_center_x <= max_save_x:
            self._last_lane_center_x = float(lane_center_x)
        elif self._last_lane_center_x is None:
            # If no previous value, use image center instead of extreme value
            self._last_lane_center_x = img_c

        image_center_x = float(w) * 0.5
        offset = (lane_center_x - image_center_x) / max(1.0, image_center_x)

        # Apply lane change offset when we have detection OR during the commit window.
        # Without this, a brief hold cancels the lane change and we can get stuck behind
        # the obstacle while LIDAR speed cap stops the car.
        now_sec = self._now_sec()
        commit_active = now_sec <= float(self._lane_change_commit_until)
        lane_change_active = ('hold' not in chosen_mode) or commit_active
        lane_change_offset = self._update_lane_change_offset(active=lane_change_active)
        offset = offset + float(lane_change_offset)

        # Add recovery steering when in extended hold mode
        offset = offset + self._recovery_steer

        heading_err = 0.0
        if self._use_heading and ('hold' not in chosen_mode):
            heading_err = self._estimate_heading_error_rad(
                mask=mask,
                lane_center_x_near=float(lane_center_x),
                lane_width_px=float(lane_width_px),
                margin_px=int(margin_px),
                min_sep=int(min_sep),
            )
        # Smooth the heading estimate; it's inherently noisier than lateral offset.
        ha = self._clamp(float(self._heading_alpha), 0.0, 1.0)
        heading_err = (1.0 - ha) * float(self._last_heading_err) + ha * float(heading_err)
        heading_err = float(self._clamp(heading_err, -0.45, 0.45))
        self._last_heading_err = float(heading_err)

        # Guard against bogus detections (e.g., mask picking the whole road edge / noise).
        # Instead of returning, clamp offset to prevent wild steering
        if abs(float(offset)) > 1.0:
            offset = self._clamp(offset, -1.0, 1.0)
            chosen_mode = f'{chosen_mode}+offset_clamped'

        sign = 1.0 if self._steer_sign >= 0.0 else -1.0
        offset_for_cte = 0.0 if abs(float(offset)) < float(self._deadband) else float(offset)

        if self._controller == 'stanley':
            v_ref = max(0.05, float(self._target_speed))
            soft = max(0.0, float(self._stanley_softening))
            k = max(0.0, float(self._stanley_k))
            cte_term = math.atan2(k * offset_for_cte, (v_ref + soft))
            heading_term = float(self._heading_k) * float(heading_err)
            steer_target = sign * (heading_term + cte_term)
        else:
            steer_target = sign * float(self._kp) * float(offset_for_cte)

        steer_target = self._clamp(float(steer_target), -self._max_steer, self._max_steer)

        alpha = max(0.0, min(1.0, float(self._alpha)))
        steer = (1.0 - alpha) * float(self._last_steer) + alpha * float(steer_target)
        steer = self._limit_steer_rate(float(steer))
        self._last_steer = float(steer)

        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._frame_id
        # Slow down as steering increases to reduce curve run-off.
        max_steer = max(1e-3, float(self._max_steer))
        steer_frac = abs(float(steer)) / max_steer
        scale = 1.0 - max(0.0, float(self._speed_steer_scale)) * steer_frac
        speed = max(float(self._min_speed), float(self._target_speed) * float(scale))

        # Extra slow-down when we are blind (hold/recovery), so we can reacquire markings.
        if 'hold' in chosen_mode:
            rec = float(self._recovery_speed)
            rec = self._clamp(rec, 0.05, float(self._target_speed))
            speed = min(float(speed), rec)
        else:
            # During lane change, reduce speed slightly for stability.
            if abs(float(lane_change_offset)) > 1e-3:
                lcs = self._clamp(float(self._lane_change_speed_scale), 0.30, 1.0)
                speed = float(speed) * float(lcs)
        out.drive.speed = float(speed)
        out.drive.steering_angle = float(steer)

        if self._debug:
            t = float(self.get_clock().now().nanoseconds) * 1e-9
            if (t - self._last_debug_t) >= max(0.1, float(self._debug_period_sec)):
                self._last_debug_t = t
                self.get_logger().info(
                    f'seg={seg_mode} mode={chosen_mode} white_px={white_px} '
                    f'peaks={peaks} lane_center_x={lane_center_x:.1f} '
                    f'offset={offset:+.3f} head={heading_err:+.3f} '
                    f'ctrl={self._controller} steer={steer:+.3f} speed={speed:.2f} '
                    f'lane={self._desired_lane}'
                )

        self._publisher.publish(out)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = LaneFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except RCLError:
            pass
