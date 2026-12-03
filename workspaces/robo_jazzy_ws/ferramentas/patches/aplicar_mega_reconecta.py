#!/usr/bin/env python3
"""MEGA_RECONECTA (27/11/2026) - hardware_bridge_node.cpp: serial aberta mas mudo -> fecha e reabre.

Log 27/11 11:28 e 11:46: /scan, IMU e TF odom pararam juntos (60-160 s, 'LiDAR parado'), ponte sem erro:
read() so devolvia 0 bytes, a ponte so publicava diagnostico 'telemetry is stale' e nunca reconectava.
Agora: com RX ja visto e nada ha rx_stall_reconnect_s (2,5 s), fecha a porta e reabre em 0,5 s
(reabrir com HUPCL reseta o Mega pelo DTR do CH340: ~2 s de boot + 5 s ate o TX de comandos).
Sem RX nenhum 12 s depois de abrir: idem. 0 = como antes (ros2 param set /robo_hardware rx_stall_reconnect_s 0.0).
Build: colcon build --packages-select robo_hardware
Uso: python3 aplicar_mega_reconecta.py [--arquivo copia.cpp] [--desfazer]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _patch_texto import rodar
ARQ = os.path.expanduser('~/robo_jazzy_ws/src/robo_hardware/src/hardware_bridge_node.cpp')
TROCAS = [
    ('command_timeout_s_ = declare_parameter<double>("command_timeout_s", 0.25);\n',
     'command_timeout_s_ = declare_parameter<double>("command_timeout_s", 0.25);\n'
     '    rx_stall_reconnect_s_ = declare_parameter<double>("rx_stall_reconnect_s", 2.5);  // MEGA_RECONECTA (27/11)\n'),
    ('        host_rx_bytes_ += static_cast<uint64_t>(count);\n',
     '        host_rx_bytes_ += static_cast<uint64_t>(count);\n'
     '        if (!rx_since_open_ && mega_reconnects_ > 0) {  // MEGA_RECONECTA\n'
     '          RCLCPP_WARN(get_logger(), "MEGA_RECONECTA %d: dados voltaram %.1f s depois de reabrir",\n'
     '            mega_reconnects_, (steady_clock_.now() - serial_open_time_).seconds());\n'
     '        }\n'
     '        last_rx_time_ = steady_clock_.now();  // MEGA_RECONECTA\n'
     '        rx_since_open_ = true;\n'),
    ('  rclcpp::Time serial_open_time_{0, 0, RCL_STEADY_TIME};\n',
     '  rclcpp::Time serial_open_time_{0, 0, RCL_STEADY_TIME};\n'
     '  rclcpp::Time last_rx_time_{0, 0, RCL_STEADY_TIME};  // MEGA_RECONECTA\n'
     '  bool rx_since_open_{false};\n'
     '  double rx_stall_reconnect_s_{2.5};\n'
     '  int mega_reconnects_{0};\n'),
    ('    reset_heading_hold();\n  }\n\n  void handle_serial_error',
     '    reset_heading_hold();\n    rx_since_open_ = false;  // MEGA_RECONECTA\n  }\n\n  void handle_serial_error'),
    ('    pollfd descriptor{};\n',
     '    // MEGA_RECONECTA (27/11): serial aberta mas muda -> fecha e reabre (reabrir reseta o Mega)\n'
     '    rx_stall_reconnect_s_ = get_parameter("rx_stall_reconnect_s").as_double();\n'
     '    if (rx_stall_reconnect_s_ > 0.0) {\n'
     '      const auto agora = steady_clock_.now();\n'
     '      const double mudo = rx_since_open_ ? (agora - last_rx_time_).seconds() :\n'
     '        (agora - serial_open_time_).seconds() - 9.5;\n'
     '      if (mudo > rx_stall_reconnect_s_) {\n'
     '        ++mega_reconnects_;\n'
     '        RCLCPP_ERROR(\n'
     '          get_logger(), "MEGA_RECONECTA %d: serial sem RX ha %.1f s (%s): fecho e reabro %s",\n'
     '          mega_reconnects_, rx_since_open_ ? mudo : mudo + 9.5,\n'
     '          rx_since_open_ ? "parou no meio" : "nada desde que abri", serial_port_.c_str());\n'
     '        close_serial();\n'
     '        next_reconnect_time_ = agora + rclcpp::Duration::from_seconds(0.5);\n'
     '        return;\n'
     '      }\n'
     '    }\n'
     '    pollfd descriptor{};\n'),
]
if __name__ == '__main__':
    rodar('mega_reconecta', 'MEGA_RECONECTA', ARQ, TROCAS, doc=__doc__)
