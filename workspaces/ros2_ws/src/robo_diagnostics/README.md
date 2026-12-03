# Registro central dos testes

O pacote inicia uma sessao antes dos demais nos e cria, em ordem cronologica:

- `todos_os_nos.log`: mensagens publicadas por todos os nos em `/rosout`;
- `eventos.log`: mudancas importantes de TF, lifecycle, metas e movimento;
- `telemetria.csv`: amostra por segundo de pose, comandos, LiDAR e planos;
- `resumo.txt`: estado atual/final, contadores e principais avisos;
- `nos_e_topicos.txt`: ultimo inventario do grafo ROS;
- `raw_ros_logs/`: copia dos logs ROS criados desde o inicio da sessao;
- `bag/`: gravacao reproduzivel dos topicos selecionados.

O registrador tambem destaca comando de re, perda entre `/cmd_vel_nav` e
`/cmd_vel` e comando de movimento sem mudanca correspondente na odometria.

Inicie este terminal primeiro e encerre-o por ultimo:

    ros2 launch robo_diagnostics test_session.launch.py test_name:=retorno

Para um teste curto sem rosbag:

    ros2 launch robo_diagnostics test_session.launch.py \
      test_name:=somente_log record_bag:=false

Mostrar o ultimo resumo:

    ros2 run robo_diagnostics latest_report

Criar um arquivo pequeno para compartilhar, sem o rosbag:

    ros2 run robo_diagnostics pack_test

Incluir o rosbag somente quando for necessario reproduzir todos os dados:

    ros2 run robo_diagnostics pack_test --include-bag
