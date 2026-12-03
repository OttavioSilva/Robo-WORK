source /opt/ros/jazzy/setup.bash
source /home/marcos/robo_jazzy_ws/install/setup.bash
export ROS_DOMAIN_ID=0
echo 'Diagnostico: grava apenas sensores/costmaps/comandos por 3 minutos; nenhum movimento automatico.'
timeout --signal=INT --kill-after=15s 180s ros2 bag record --storage mcap --include-hidden-topics --qos-profile-overrides-path /home/marcos/robo_jazzy_ws/ferramentas/gravacao_qos.yaml -o /home/marcos/bags/diagnostico_pontos_curva_20261116_112631 /scan_raw /scan_front /scan_nav /imu/data /odom /tf /tf_static /map /local_costmap/costmap_raw /global_costmap/costmap_raw /bloqueio_virtual /virtual_wall/keepout_mask /collision_monitor_state /cmd_vel /cmd_vel_nav /cmd_vel_smoothed /rosout /diagnostics
printf '\nGravacao encerrada; dados em /home/marcos/bags/diagnostico_pontos_curva_20261116_112631\n'
exec bash --rcfile /home/marcos/robo_jazzy_ws/entregas/correcao_perfil_20261116/diagnostico.rc -i
