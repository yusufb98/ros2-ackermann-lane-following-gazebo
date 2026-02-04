from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    debug = LaunchConfiguration('debug')
    debug_period_sec = LaunchConfiguration('debug_period_sec')
    tuning = LaunchConfiguration('tuning')
    use_lidar_override = LaunchConfiguration('use_lidar_override')
    lidar_override_sec = LaunchConfiguration('lidar_override_sec')
    use_lidar_speed_cap = LaunchConfiguration('use_lidar_speed_cap')
    lidar_speed_cap_sec = LaunchConfiguration('lidar_speed_cap_sec')

    def _make_nodes(context, *args, **kwargs):
        tuning_value = (tuning.perform(context) or '').strip().lower()

        # Presets for quick A/B testing. Goal: recover the "2 steps earlier" feel
        # by letting you switch without editing files.
        presets = {
            # Most conservative (more stable, slower lane change)
            'v1': {
                'controller': 'p',
                'kp_steering': 0.52,
                'max_steering_angle': 0.40,
                'target_speed': 0.26,
                'min_speed': 0.22,
                'speed_steer_scale': 0.85,
                'max_steer_rate_rad_s': 1.6,
                'steer_alpha': 0.48,
                'lane_change_offset_left': -0.05,
                'lane_change_offset_right': 0.0,
                'lane_change_ramp_sec': 1.6,
                'lane_center_shift_frac': 0.18,
                'lane_change_speed_scale': 0.65,
            },
            # Balanced (often a good "previous stable" starting point)
            'v2': {
                'controller': 'stanley',
                'stanley_k': 1.5,
                'stanley_softening': 0.20,
                'heading_k': 0.75,
                'heading_alpha': 0.40,
                'kp_steering': 0.56,
                'max_steering_angle': 0.42,
                'target_speed': 0.28,
                'min_speed': 0.24,
                'speed_steer_scale': 0.82,
                'max_steer_rate_rad_s': 2.0,
                'steer_alpha': 0.44,
                # Stronger left lane change so we actually clear the obstacle.
                'lane_change_offset_left': -0.14,
                'lane_change_offset_right': 0.0,
                'lane_change_ramp_sec': 1.0,
                'lane_center_shift_frac': 0.22,
                'lane_change_speed_scale': 0.85,
                # When we only see divider+one boundary, shift about half-lane.
                'two_peak_lane_change_shift_frac': 0.65,
                # Ignore road-edge artifacts which were being picked as peaks (e.g., x~20px).
                'roi_x_margin_frac': 0.08,
            },
            # Current/fast (closer to earlier aggressive tuning)
            'v3': {
                'controller': 'stanley',
                'stanley_k': 1.8,
                'stanley_softening': 0.18,
                'heading_k': 0.85,
                'heading_alpha': 0.40,
                'kp_steering': 0.60,
                'max_steering_angle': 0.45,
                'target_speed': 0.30,
                'min_speed': 0.25,
                'speed_steer_scale': 0.80,
                'max_steer_rate_rad_s': 2.5,
                'steer_alpha': 0.40,
                'lane_change_offset_left': -0.06,
                'lane_change_offset_right': 0.0,
                'lane_change_ramp_sec': 1.2,
                'lane_center_shift_frac': 0.22,
                'lane_change_speed_scale': 0.80,
            },
        }

        if tuning_value not in presets:
            tuning_value = 'v2'

        lf_preset = presets[tuning_value]

        lane_follower_params = {
            'default_lane': 'right',
            # For image-x convention (right is +x) and +steer=left, the correct
            # mapping is typically negative (offset right -> steer right).
            'steering_sign': -1.0,
            'recovery_speed': 0.18,
            'recovery_steer_base': 0.20,
            'recovery_osc_period_frames': 22,
            'roi_y_start': 0.45,  # Daha fazla görüntü al
            'expected_lane_width_px': 150.0,
            'white_v_min': 150,  # Daha düşük eşik
            'white_s_max': 100,  # Daha geniş saturation aralığı
            'use_tophat_fallback': True,
            'tophat_ksize': 15,
            'tophat_thresh': 20,
            'lane_change_commit_sec': 1.4,
            'use_heading': True,
            'debug': debug,
            'debug_period_sec': debug_period_sec,
        }
        lane_follower_params.update(lf_preset)

        return [
            Node(
                package='automated_car',
                executable='lane_follower',
                name='lane_follower',
                output='screen',
                parameters=[lane_follower_params],
            ),
            Node(
                package='automated_car',
                executable='lane_obstacle_switcher',
                name='lane_obstacle_switcher',
                output='screen',
                parameters=[
                    {
                        'scan_topic': '/scan',
                        'output_topic': '/lane/desired_lane',
                        'default_lane': 'right',
                        # Switch earlier so lane change completes before we get too close.
                        'obstacle_distance': 6.0,
                        'front_sector_deg': 60.0,
                        # Narrower cone for clearing so we don't stay "blocked" while passing alongside.
                        'clear_front_sector_deg': 25.0,
                        'min_valid_range': 0.20,
                        'switch_hold_sec': 8.0,
                        'cooldown_sec': 10.0,
                        'require_valid_range_to_clear': True,
                        'clear_confirm_sec': 1.2,
                        'clear_hysteresis_m': 0.4,
                        'debug': debug,
                    }
                ],
            ),
            Node(
                package='automated_car',
                executable='lidar_avoidance',
                name='lidar_avoidance',
                output='screen',
                parameters=[
                    {
                        'scan_topic': '/scan',
                        'output_topic': '/controller/lidar_cmd',
                        'front_sector_deg': 80.0,
                        'stop_sector_deg': 25.0,
                        # Stop only when really close; otherwise just slow down.
                        'stop_distance': 0.65,
                        'hard_stop_distance': 0.14,
                        'slow_distance': 2.0,
                        'slow_speed_scale': 0.55,
                        # Make sure the cap actually goes below lane_follower's typical min speed.
                        'stop_speed_scale': 0.10,
                        'min_valid_range': 0.08,
                        # Keep this small; lane follower should do the lateral maneuver.
                        'max_steering_angle': 0.25,
                        'max_speed': 0.8,
                    }
                ],
            ),
            Node(
                package='automated_car',
                executable='mode_manager',
                name='mode_manager',
                output='screen',
                parameters=[
                    {
                        'mode': 'lane',
                        # Lidar override can fight lane-change steering and push the car off-road.
                        # Keep it optional and brief.
                        'enable_lidar_override': use_lidar_override,
                        'lidar_override_sec': lidar_override_sec,
                        # Preferred behavior: fuse LIDAR as a speed cap (slow/stop) while
                        # keeping steering from lane follower.
                        'enable_lidar_speed_cap': use_lidar_speed_cap,
                        'lidar_speed_cap_sec': lidar_speed_cap_sec,
                    }
                ],
            ),
            Node(
                package='automated_car',
                executable='safety_gate',
                name='safety_gate',
                output='screen',
            ),
        ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'debug',
                default_value='false',
                description='Enable verbose INFO logs from controllers.',
            ),
            DeclareLaunchArgument(
                'debug_period_sec',
                default_value='0.5',
                description='Min seconds between debug prints (when debug=true).',
            ),
            DeclareLaunchArgument(
                'tuning',
                default_value='v2',
                description='Tuning preset: v1 (stable), v2 (balanced), v3 (fast).',
            ),
            DeclareLaunchArgument(
                'use_lidar_override',
                default_value='false',
                description='Enable ModeManager LIDAR override (can destabilize overtakes).',
            ),
            DeclareLaunchArgument(
                'lidar_override_sec',
                default_value='0.20',
                description='Seconds to keep LIDAR override after last LIDAR cmd.',
            ),
            DeclareLaunchArgument(
                'use_lidar_speed_cap',
                default_value='true',
                description='Use LIDAR to cap speed (slow/stop) without steering override.',
            ),
            DeclareLaunchArgument(
                'lidar_speed_cap_sec',
                default_value='0.50',
                description='Seconds to apply LIDAR speed cap after last LIDAR cmd.',
            ),
            OpaqueFunction(function=_make_nodes),
        ]
    )
