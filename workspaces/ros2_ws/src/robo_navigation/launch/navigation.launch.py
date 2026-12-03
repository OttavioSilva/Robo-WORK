"""Compatibilidade: o perfil padrao e o diagnostico baseado em odometria."""

from robo_navigation.nav2_profile import generate_profile_launch


def generate_launch_description():
    return generate_profile_launch("odom")
