# Ponte serial da base

Traduz o protocolo binario do Arduino Mega e usa, por padrao:

- porta /dev/ttyUSB0;
- baud 115200;
- entrada de movimento /cmd_vel;
- LiDAR bruto /scan_raw;
- rodas /wheel_ticks e /wheel_speeds;
- IMU diagnostica /imu/data_raw.

O executavel ativo e unicamente base_bridge_node. O codigo legado bridge_node
foi removido para evitar outra cadeia de comandos/odometria.

    ros2 launch robo_base_bridge base_bridge.launch.py

Para publicar tambem o modelo do robo:

    ros2 launch robo_base_bridge bringup.launch.py
