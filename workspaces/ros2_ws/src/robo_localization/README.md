# Localizacao

O no de odometria mecanum publica /odom_wheels sem TF. O EKF filtra essas
velocidades, publica /odom e e o unico responsavel pelo TF
odom -> base_link.

O MPU-6050 continua disponivel em /imu/data_raw para diagnostico, mas nao
entra no EKF enquanto o drift de yaw nao estiver confiavel.

    ros2 launch robo_localization fusion.launch.py
