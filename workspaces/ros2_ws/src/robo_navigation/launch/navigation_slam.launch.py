"""Nav2 com SLAM: costmap global usa map e o local usa odom."""

from robo_navigation.nav2_profile import generate_profile_launch


def generate_launch_description():
    return generate_profile_launch("slam")
