from launch import LaunchDescription
from launch_ros.actions import Node

# levine_obs with the gap-fill planner (pour a medium into the gaps, drive
# through the cast). Tuned with gap_follow/scripts/lap_trial.py
# (--exe gap_fill/gap_fill_node): 21/21 clean laps, mean 22.9 s, median 21.5 s
# (gap_follow's tuned launch: ~29 s). About 1 lap in 3 has one short back-up
# in the box slalom or at the hairpin round the box at x = 10 m.
EXECUTABLE = 'gap_fill_node'

PARAMS = {
    # The hallway's direction comes from the right wall's angle, as in
    # gap_follow. 'right' works both ways round the Levine loop.
    'use_wall': True,
    'wall_side': 'right',

    # Stop and back up a little when there is no way forward.
    'back_up': True,

    # The simulator's car steers up to 0.4189 rad. MEASURE the real car's
    # limit before using a launch file like this on it.
    'max_steering': 0.41,

    # The box slalom near x = 0 and the hairpin round the box at x = 10 m
    # leave about 5 cm a side. With the default 5 cm of metal margin the cast
    # doesn't get through them at all; with the default 5 cm contact margin no
    # simulated drive does. 2 cm passes both, every time.
    'fill_margin': 0.02,
    'hard_margin': 0.02,

    # Hairpins at full lock only go as simulated at a crawl (the wheels lag,
    # the tyres slip). 1.0 m/s ran wide round the box at x = 10 m and got
    # stuck about 1 lap in 4; 0.8 didn't in 4/4, then 21/21.
    'lock_speed': 0.8,

    # Speed: 8 m/s on the long hallways (the car reaches ~7). Side room sets
    # the speed elsewhere: 0.8 m/s + 20 per m of room. Gains of 5 and 8 capped
    # the car at 3.3 and 4.8 m/s everywhere (laps 33 s and 27 s). Lower top
    # speeds were no more reliable once grip (below) capped the steering.
    'max_speed': 8.0,
    'narrow_gain': 20.0,
    'min_speed': 0.5,
    'lateral_accel': 5.0,
    'brake_decel': 4.0,

    # Steering is capped so the tyres hold it at the current speed. Without
    # this, at 5 m/s the planner once asked for 0.39 rad (about 30 m/s^2
    # sideways) and spun the car into a wall. MEASURE on the real car.
    'grip': 7.0,
}


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gap_fill',
            executable=EXECUTABLE,
            name='gap_fill_node',
            output='screen',
            parameters=[PARAMS],
        ),
    ])
