# Odometria mecanum

Integra /wheel_speeds na convencao ROS validada:

- +x: frente;
- +y: esquerda;
- +z: giro anti-horario.

Foram preservados raio 0,055 m, dimensoes cinematicas 0,551 m x 0,430 m e os
fatores calibrados FL/FR/RL/RR. A antiga opcao swap_lateral_rotation foi
removida para existir uma unica convencao.

Quando iniciada por robo_localization, publica /odom_wheels e deixa o EKF como
unico publicador do TF.
