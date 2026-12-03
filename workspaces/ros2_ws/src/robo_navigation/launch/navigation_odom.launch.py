"""Nav2 sem mapa: ambos os costmaps usam uma janela movel em odom."""

from robo_navigation.nav2_profile import generate_profile_launch


def generate_launch_description():
    return generate_profile_launch("odom")
