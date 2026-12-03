"""Nav2 MPPI em odom, sincronizado com o relogio do Gazebo."""

from robo_navigation.nav2_profile import generate_profile_launch


def generate_launch_description():
    return generate_profile_launch(
        "odom",
        use_sim_time=True,
        controller="mppi",
        final_cmd_vel_topic="/sim/cmd_vel",
        global_costmap_dimensions=(20, 8),
    )
