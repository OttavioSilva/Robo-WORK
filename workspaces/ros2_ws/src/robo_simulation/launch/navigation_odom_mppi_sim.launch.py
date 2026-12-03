"""Nav2 MPPI em odom com o comando final isolado do hardware."""

from robo_navigation.nav2_profile import generate_profile_launch


def generate_launch_description():
    return generate_profile_launch(
        "odom",
        controller="mppi",
        final_cmd_vel_topic="/sim/cmd_vel",
        global_costmap_dimensions=(20, 8),
    )
