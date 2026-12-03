"""Nav2 em odom com publicacoes extras para diagnostico visual."""

from robo_navigation.nav2_profile import generate_profile_launch


def generate_launch_description():
    return generate_profile_launch("odom", debug=True)
