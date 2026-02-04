# Module: lane_follower

## Purpose
Follow lane markings from a camera image and publish Ackermann commands.

## Inputs
- Topic: `/camera/image_raw` (`sensor_msgs/msg/Image`)

## Outputs
- Topic: `/controller/lane_cmd` (`ackermann_msgs/msg/AckermannDriveStamped`)

## Behavior (MVP)
- Extract a bottom ROI from the camera image
- Segment lane markings into a binary mask
- Estimate lane center offset in image space (supports multi-lane via `/lane/desired_lane`)
- Convert offset to a steering command (proportional control + steering low-pass)
- Optionally reduce speed as steering magnitude increases

## Parameters
- `image_topic` (string, default: `/camera/image_raw`)
- `output_topic` (string, default: `/controller/lane_cmd`)
- `target_speed` (double, default: `0.8`)
- `max_steering_angle` (double, default: `0.6`)
- `kp_steering` (double, default: `0.5`)
- `steering_sign` (double, default: `-1.0`) — sign convention for converting image offset to steering
- `expected_lane_width_px` (double, default: `320.0`) — used when only one lane edge is visible
- `steer_alpha` (double, default: `0.35`) — low-pass filter on steering (0..1)
- `deadband` (double, default: `0.02`) — small offsets produce zero steering
- `min_white_pixels` (int, default: `200`) — detection threshold
- `frame_id` (string, default: `base_link`)

### Segmentation (HSV)
- `white_v_min` (int, default: `200`) — minimum Value (V) for white detection
- `white_s_max` (int, default: `80`) — maximum Saturation (S) for white detection
- `mask_open_ksize` (int, default: `3`) — morphological open kernel size

### Segmentation fallback (Top-hat)
Used when HSV mask becomes saturated (e.g., bright road surfaces).

- `use_tophat_fallback` (bool, default: `true`)
- `tophat_ksize` (int, default: `21`)
- `tophat_thresh` (int, default: `25`)
- `mask_saturation_frac` (double, default: `0.85`) — switch to fallback if mask coverage exceeds this fraction

### ROI and robustness
- `roi_y_start` (double, default: `0.60`) — ROI starts at `roi_y_start * image_height`
- `roi_x_margin_frac` (double, default: `0.03`) — ignores extreme left/right edges
- `max_lane_center_jump_px` (double, default: `140.0`) — per-frame clamp for lane center changes

### Multi-lane
- `desired_lane_topic` (string, default: `/lane/desired_lane`)
- `default_lane` (string, default: `right`) — `left|right|center`

### Peak extraction
- `peak_min_separation_px` (int, default: `60`)
- `peak_min_fraction` (double, default: `0.20`)
- `peak_max_count` (int, default: `7`) — consider up to N peaks before filtering/selection
- `peak_width_min_frac` (double, default: `0.40`) — relative to expected adjacent lane width
- `peak_width_max_frac` (double, default: `1.60`) — relative to expected adjacent lane width
- `peaks_span_center_min_frac` (double, default: `0.10`) — used as a sanity margin around the image center; detections that are fully on one side are treated as unreliable

### Debug
- `debug` (bool, default: `false`)
- `debug_period_sec` (double, default: `0.5`)

### Speed reduction
- `min_speed` (double, default: `0.5`)
- `speed_steer_scale` (double, default: `0.6`)

## Notes
This MVP expects `cv_bridge` to be available.

### Detection Modes

The lane follower uses multiple detection modes based on the number and position of detected lane markings:

| Mode | Description |
|------|-------------|
| `3cluster` | 4+ peaks detected, clustered into triplet (left/center/right lines) |
| `3peaks` | Exactly 3 peaks detected |
| `2peaks_right` | 2 peaks spanning image center, following right lane |
| `2peaks_left_edge` | 2 peaks on left side, steering toward center |
| `1peak` | Single peak detected, using lane width estimate |
| `hold` | No detection, maintaining last known lane center |
| `hold_drift` | Extended hold, gradually drifting toward image center |
| `hold_recovery` | Long hold, applying recovery steering based on last peak side |

### Recovery Behavior

When the vehicle loses lane detection for extended periods:
1. First 5 frames: Hold last known lane center
2. Frames 5-15: Gradually drift toward image center (hold_drift)
3. After 15 frames: Apply recovery steering opposite to last seen peak direction (hold_recovery)

### Robustness Details
- If only 1 peak is detected near the image edges, the node prefers the last valid lane center.
- If 2 peaks are detected but both lie on the same side of the image, the node prefers the last valid lane center.
- If 3+ peaks exist but the best/clustered triplet is still fully on one side, the node prefers holding the last valid lane center instead of guessing.
- Lane width estimate is updated only on reliable 2/3-line detections; hold modes do not update lane width.
- Extreme lane center values (outside 25%-75% of image width) are not saved, preventing stuck states.
