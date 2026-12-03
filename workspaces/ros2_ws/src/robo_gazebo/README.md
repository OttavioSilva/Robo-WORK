# Gates mecanum no Gazebo Harmonic

Este pacote e separado de `robo_simulation`. Ele valida somente a camada de
fisica 3D e nao inicia Arduino, base bridge, LiDAR fisico ou Nav2.

## Contrato de seguranca

- recebe comandos exclusivamente em `/sim/cmd_vel`;
- publica odometria exata do Gazebo em `/ground_truth/odom`;
- nao cria nem conecta o topico fisico `/cmd_vel`;
- o no de teste sempre publica zero quando esta ocioso ou termina;
- o movimento comeca somente pelo servico `/gazebo_gate/start`.

O modelo usa geometria primitiva local. Nenhum mesh ou modelo e baixado da
internet. O plugin `gz::sim::systems::MecanumDrive`, incluido no Gazebo
Harmonic, controla as quatro juntas.

## Primeiro gate

Com todos os launches anteriores encerrados e o Arduino desconectado:

```bash
source /opt/ros/jazzy/setup.bash
source /home/marcos/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch robo_gazebo mecanum_gate.launch.py
```

Em outro terminal, confirme que `/cmd_vel` nao existe, que `/sim/cmd_vel` esta
isolado e que a odometria chegou:

```bash
source /opt/ros/jazzy/setup.bash
source /home/marcos/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42

ros2 topic info /cmd_vel
ros2 topic info /sim/cmd_vel -v
timeout 6 ros2 topic hz /ground_truth/odom
```

Inicie uma unica sequencia curta:

```bash
ros2 service call /gazebo_gate/start std_srvs/srv/Trigger "{}"
```

Ela comanda, nessa ordem:

1. frente a `0,08 m/s` por `2 s`;
2. parada de `1 s`;
3. lateral esquerda a `0,08 m/s` por `2 s`;
4. parada de `1 s`;
5. rotacao anti-horaria a `0,30 rad/s` por `2 s`;
6. comando zero.

Consulte as medidas finais:

```bash
ros2 service call /gazebo_gate/status std_srvs/srv/Trigger "{}"
```

Interrompa a qualquer momento:

```bash
ros2 service call /gazebo_gate/stop std_srvs/srv/Trigger "{}"
```

Este gate ainda nao contem LiDAR, IMU, o ambiente fisico nem Nav2. Esses itens
serao adicionados somente depois de confirmar frente, lateral e rotacao.

## Segundo gate: LiDAR e obstaculos

O Gate 2 preserva o controle mecanum aprovado e acrescenta:

- GPU LiDAR com 180 raios, 8 Hz e alcance de 0,08 a 6 m;
- topico bruto `/scan_raw` com frame `laser_raw`;
- o filtro existente `robo_lidar`, configurado sem espelhamento para o Gazebo;
- topico frontal `/scan_front`;
- tres obstaculos estaticos visiveis e colidiveis;
- monitor somente de leitura em `/gazebo_lidar_gate/status`.

Ele ainda nao inicia Nav2, SLAM, Arduino ou qualquer sensor fisico.

```bash
source /opt/ros/jazzy/setup.bash
source /home/marcos/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch robo_gazebo lidar_gate.launch.py
```

Em outro terminal, consulte o gate sem movimentar o robo:

```bash
source /opt/ros/jazzy/setup.bash
source /home/marcos/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42

timeout 8 ros2 topic hz /scan_raw
timeout 8 ros2 topic hz /scan_front
ros2 service call /gazebo_lidar_gate/status std_srvs/srv/Trigger "{}"
```

O resultado aprovado informa 180 raios brutos, frame `laser_raw`, retornos
finitos dos obstaculos e distancia minima entre 0,70 e 1,50 m.

## Terceiro gate: encoders e odometria real

O Gate 3 acrescenta um adaptador somente de sensores:

```text
/joint_states (Gazebo)
        -> adaptador FL/FR/RL/RR a 20 Hz
        -> /wheel_speeds com as escalas do firmware
        -> robo_odometry/odometry_node
        -> /odom
        -> comparacao com /ground_truth/odom
```

As escalas `[1.9961, 1.7802, 1.7499, 2.0476]` nao sao removidas do
`wheel_odometry`. O adaptador divide as velocidades ideais por elas para
reproduzir o sinal bruto do firmware; o no real aplica as correcoes novamente.

O launch inclui o LiDAR aprovado, mas nao inicia Nav2, Arduino ou base bridge:

```bash
source /opt/ros/jazzy/setup.bash
source /home/marcos/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch robo_gazebo odometry_gate.launch.py
```

Antes do movimento:

```bash
ros2 service call /gazebo_odometry_gate/ready std_srvs/srv/Trigger "{}"
```

Depois da sequencia mecanum:

```bash
ros2 service call /gazebo_odometry_gate/status std_srvs/srv/Trigger "{}"
```

O gate exige deslocamento e rotacao, dados recentes, erro final menor que
5 cm / 0,05 rad e nenhum pico acima de 8 cm / 0,10 rad.

## Teste final: ambiente fisico no Gazebo

O mundo `ambiente_fisico_final.sdf` reproduz o desenho medido usado na
simulacao 2D:

- area interna de 9,40 m por 3,90 m;
- corredor livre de 2,38 m;
- movel lateral de 1,85 m por 0,98 m, deixando passagem de 1,40 m;
- estreitamento posterior de 1,92 m;
- alvo automatico a 5,00 m da origem.

O launch final liga o Gazebo ao mesmo filtro de LiDAR, `wheel_odometry`, EKF,
Nav2 MPPI e monitor visual usados nos testes anteriores. A ida e o retorno sao
executados pelo servico `/round_trip/start`. O unico comando final continua
sendo `/sim/cmd_vel`; `robo_base_bridge`, Arduino e `/cmd_vel` fisico nao sao
iniciados.

Com todos os terminais ROS fechados e o Arduino desconectado:

```bash
source /opt/ros/jazzy/setup.bash
source /home/marcos/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch robo_gazebo final_ambiente_fisico.launch.py
```

Antes de iniciar, confirme em outro terminal:

```bash
source /opt/ros/jazzy/setup.bash
source /home/marcos/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42

ros2 topic info /cmd_vel
for no in controller_server planner_server bt_navigator velocity_smoother collision_monitor; do
  printf '%-22s ' "$no"
  ros2 lifecycle get "/$no"
done
ros2 service call /round_trip/status std_srvs/srv/Trigger "{}"
```

`/cmd_vel` deve ser desconhecido, os cinco nos devem estar `active [3]` e a
automacao deve estar `AGUARDANDO`. Inicie uma unica sequencia:

```bash
ros2 service call /round_trip/start std_srvs/srv/Trigger "{}"
```

O robo deve contornar o movel, chegar a 5 m, aguardar 2 s e retornar sozinho.
Nao envie metas pelo RViz durante a sequencia. A interrupcao segura e:

```bash
ros2 service call /round_trip/cancel std_srvs/srv/Trigger "{}"
```

Ao final, consulte:

```bash
ros2 service call /round_trip/status std_srvs/srv/Trigger "{}"
ros2 run robo_diagnostics latest_report
```

O resultado aprovado e `estado=CONCLUIDO`, ultima meta `SUCCEEDED`, robo
proximo da origem e nenhum `ERROR` ou `FATAL`.

O mundo final usa passo fisico de 10 ms (100 Hz). O Gate 3 isolado preserva
seu mundo de 1 ms; a reducao vale apenas para o ensaio completo, no qual
Gazebo, MPPI, RViz, EKF e diagnostico executam simultaneamente. O watchdog da
automacao tolera ate 5 s de pausa de renderizacao, enquanto o
`collision_monitor` continua bloqueando comandos apos 1 s sem LiDAR.
