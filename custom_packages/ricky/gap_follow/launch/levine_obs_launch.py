from launch import LaunchDescription
from launch_ros.actions import Node

# levine_obs: obstacles and a slalom. Careful tuning.
# A long fixed look-ahead (4 m) lets the car see the L-shaped dead end in time.
EXECUTABLE = 'reactive_node'

PARAMS = {
    # Wall advisor. 'right' works in both directions on the Levine maps:
    # the inner wall clockwise, the outer wall counter-clockwise.
    'follow_wall': True,
    'wall_side': 'right',
    'wall_distance': 0.75,

    # Stop and back up a little when no ghost can move forward.
    'back_up': True,
    # Slow, precise THREAD mode for tight gaps.
    'use_thread': True,

    # The simulator's car steers up to 0.4189 rad. MEASURE the real car's
    # limit before using a launch file like this on it.
    'max_steering': 0.41,

    # Lap-time tuning (counter-clockwise from the default start pose, sim).
    # Measured with scripts/lap_trial.py: was 46.6 s, now about 29.2 s, and
    # 14/14 laps clean in validation. See the notes on each value for the
    # failure it is kept clear of.
    #
    # 4.0 m/s only on open stretches (right side, top, left side). At 4.5 the
    # car runs too wide in the top hallway and climbs the left wedge's slope
    # (1 failure in 16 laps).
    'max_speed': 4.0,
    'min_speed': 0.5,
    'side_margin': 0.2,      # room the car likes to keep on each side (m)
    'lookahead_time': 1.2,
    'lookahead_min': 4.0,
    'lookahead_max': 4.0,
    # 5.0, not more: at 5.5-6.0 the car runs wide out of the bottom-right
    # corner, ends up nose-in to the right corridor's wall, backs up, and
    # sometimes turns around and laps the wrong way.
    'lateral_accel': 5.0,
    'brake_decel': 4.0,

    # THREAD ghosts look 2.2 m ahead (default 1.8). In the top hallway the
    # passage suddenly narrows from 1.6 m to 0.6 m; the dead-end pocket next
    # to the gap is about 1.8 m deep, so 1.8 m ghosts saw it as open and drove
    # in (clockwise). 2.2 m ghosts reach the wall at the back and pick the gap.
    # NOTE: the value below is 1.8, not the 2.2 this comment describes. The
    # lap-time tuning was done with 1.8 (counter-clockwise only).
    'thread_horizon': 1.8,
    # THREAD speed: 0.8 in the tightest spots, 2.0 with 0.10 m of room.
    # thread_speed_max must stay at 2.0: at 2.3-2.5 the car reaches the
    # L-shaped bar (top-left) too fast to jog north around it and drives into
    # the 0.75 m wide dead-end pocket under the bar, then gets stuck backing
    # up. thread_speed 1.0 thins the speed-dependent margins too much
    # (crashes just after the left wedge).
    'thread_speed': 0.8,
    'thread_speed_max': 2.0,
    'thread_fast_clearance': 0.10,
    # With the faster THREAD speeds the car kept steering hard left past
    # straight when leaving the bottom-right corner ("left now, straighten
    # later", replanned every 20 ms), weaved and got stuck at (10.1, 3.5).
    # Less reluctance to change the plan (default 0.5) fixes it.
    'thread_commit_weight': 0.2,
    # Each THREAD ghost also checks 3 m straight on past its end (default
    # 2 m), so the dead-end pocket under the L-shaped bar looks blocked early
    # enough to steer around the bar. Also a bit faster (less hesitation).
    'thread_lookahead': 3.0,
    # Use THREAD mode less and leave it sooner: only when the best cruise path
    # is blocked within 1.0 m (default 1.5), and after 5 open plans (default 10).
    'thread_enter_free': 1.0,
    'thread_exit_plans': 5,
}


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gap_follow',
            executable=EXECUTABLE,
            name='reactive_node',
            output='screen',
            parameters=[PARAMS],
        ),
    ])
