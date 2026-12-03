# Ambiente virtual 2D do robo mecanum

Versao preparada em 27/08/2026 para ROS 2 Jazzy.

## O que foi acrescentado

- novo pacote `robo_simulation`;
- base mecanum virtual com movimento longitudinal, lateral e rotacao;
- emulacao de `/wheel_speeds`, `/wheel_ticks`, `/motor_pwm` e `/base_status`;
- LiDAR 2D virtual com a mesma geometria e orientacao bruta do sensor real;
- comparacao automatica entre `/odom` e `/ground_truth/odom`;
- sala virtual de 6 m por 6 m com tres obstaculos;
- falhas controladas de encoder e timestamp;
- isolamento do comando final em `/sim/cmd_vel`.

O modo fisico permanece com os mesmos comandos e com o topico `/cmd_vel`.

## Instalacao segura

Pare todas as sessoes ROS antes de substituir os fontes. Nao e necessario
conectar Arduino, LiDAR ou alimentacao dos motores.

Primeiro preserve o codigo atual:

```bash
tar -C /home/marcos/ros2_ws \
  -czf /home/marcos/robo_codigo_antes_simulacao_2026-08-27.tar.gz \
  src
```

Extraia este arquivo sobre o workspace:

```bash
tar -xzf /home/marcos/robo_codigo_jazzy_simulacao_2d_2026-08-27.tar.gz \
  -C /home/marcos/ros2_ws
```

Compile:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/marcos/ros2_ws
colcon build --symlink-install --packages-up-to robo_simulation
source install/setup.bash
```

## Primeiro teste

```bash
export ROS_DOMAIN_ID=42
ros2 launch robo_simulation simulation.launch.py \
  profile:=odom \
  rviz:=true \
  diagnostics:=false
```

Ainda nao envie uma meta. Em outro terminal, confirme:

```bash
source /opt/ros/jazzy/setup.bash
source /home/marcos/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42

echo "=== SEGURANCA DOS COMANDOS ==="
ros2 topic info /cmd_vel
ros2 topic info /sim/cmd_vel

echo "=== SENSORES VIRTUAIS ==="
timeout 8 ros2 topic hz /wheel_speeds
timeout 8 ros2 topic hz /scan_front
timeout 8 ros2 topic hz /odom

echo "=== TRANSFORMACOES ==="
ros2 run tf2_ros tf2_echo odom base_link
```

Esperado:

- `/cmd_vel` sem publisher;
- `/sim/cmd_vel` com um publisher chamado `collision_monitor`;
- `/wheel_speeds` e `/odom` proximos de 20 Hz;
- `/scan_front` proximo de 8 Hz;
- TF `odom -> base_link` disponivel.

O dominio `42` e exclusivo da simulacao. Os comandos de inspecao, metas e
servicos executados em outros terminais tambem precisam desse `export`.

Somente depois desse gate deve ser enviada a meta virtual de 30 cm descrita em
`src/robo_simulation/README.md`.

## Observacao sobre Gazebo

Esta e a primeira fase, cinemática e leve, criada para funcionar no disco atual
sem instalar pacotes grandes. Depois de confirmar a pilha ROS e liberar espaco,
o mesmo contrato de topicos podera ser ligado ao Gazebo Harmonic para acrescentar
fisica de contato e escorregamento das rodas.
