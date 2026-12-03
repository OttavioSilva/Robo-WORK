# Simulacao 2D do robo mecanum

Este pacote substitui somente a camada fisica do projeto:

- recebe o comando final em `/sim/cmd_vel`;
- publica encoders em `/wheel_speeds`;
- publica o LiDAR bruto em `/scan_raw`;
- publica `/wheel_ticks`, `/motor_pwm`, `/base_status`, `/joint_states` e
  `/imu/data_raw` para manter os diagnosticos atuais;
- publica a referencia exata em `/ground_truth/odom`.

`robo_base_bridge` nunca e iniciado. O Arduino, a porta serial e os motores nao
sao acessados. O Nav2 simulado publica em `/sim/cmd_vel`; o perfil fisico
continua publicando em `/cmd_vel`. A simulacao usa por padrao `ROS_DOMAIN_ID=42`.
Em cada terminal usado para inspecao, envio de metas ou servicos, execute antes
`export ROS_DOMAIN_ID=42`.

## Compilacao

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to robo_simulation
source install/setup.bash
```

## Primeiro gate: odometria, LiDAR e Nav2 sem mapa

Encerre antes todas as sessoes ROS do robo fisico. Depois execute:

```bash
export ROS_DOMAIN_ID=42
ros2 launch robo_simulation simulation.launch.py \
  profile:=odom \
  controller:=dwb \
  rviz:=true \
  diagnostics:=false
```

Confirme a separacao dos comandos:

```bash
export ROS_DOMAIN_ID=42
ros2 topic info /cmd_vel
ros2 topic info /sim/cmd_vel
```

Esperado: nenhum publisher em `/cmd_vel` e exatamente um publisher, o
`collision_monitor`, em `/sim/cmd_vel`.

Envie uma meta relativa de 30 cm:

```bash
ros2 action send_goal \
  /navigate_to_pose \
  nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: base_link}, pose: {position: {x: 0.30, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}, behavior_tree: ''}" \
  --feedback
```

O `simulation_accuracy_monitor` informa periodicamente o erro entre `/odom` e
`/ground_truth/odom`.

## Gate MPPI omnidirecional

O launch continua usando o DWB estavel por padrao. Para testar o MPPI sem
alterar esse ponto de retorno, encerre a sessao anterior e execute:

```bash
export ROS_DOMAIN_ID=42
ros2 launch robo_simulation simulation.launch.py \
  profile:=odom \
  controller:=mppi \
  rviz:=true \
  diagnostics:=true \
  navigation_debug:=false
```

Antes da primeira meta, confirme que os cinco lifecycle nodes estao `active`
e que `FollowPath.primary_controller` informa
`nav2_mppi_controller::MPPIController`. Teste primeiro uma meta curta em area
livre, depois ida e retorno e somente entao repita o contorno do obstaculo.

## Cenario semelhante ao ambiente fisico

O arquivo `config/ambiente_fisico.yaml` reproduz as tres medidas informadas no
desenho:

- corredor principal de `2,38 m`;
- estreitamento superior com abertura de `1,92 m`;
- movel lateral deixando passagem de `1,40 m`.

Como o desenho nao informa os comprimentos verticais, foram adotados corredor
de `7,80 m`, area alargada de `3,90 x 1,60 m` e movel de `1,85 m`. Todas essas
dimensoes ficam reunidas no mesmo YAML. A representacao conferida esta em
`docs/ambiente_fisico.svg`.

Para manter a origem odometrica e a orientacao inicial iguais a zero, o mundo
fica girado 90 graus no RViz: o corredor aparece na horizontal, seguindo `+x`.
Isso nao altera distancias, folgas, LiDAR nem colisoes.

Com todos os terminais anteriores encerrados e o Arduino desconectado:

```bash
export ROS_DOMAIN_ID=42
ros2 launch robo_simulation simulation.launch.py \
  world:=ambiente_fisico \
  profile:=odom \
  controller:=mppi \
  rviz:=true \
  diagnostics:=true \
  navigation_debug:=false
```

Os launches da simulacao usam uma janela global de `20 x 8 m`, suficiente
para exibir e planejar por toda a geometria. Os parametros do robô fisico
continuam com o tamanho original do costmap.

## Ida e volta com um unico comando

No mundo `ambiente_fisico`, o no `round_trip_test` fica aguardando e nao
publica velocidades diretamente. Quando acionado, ele:

1. exige `/odom`, `/scan_front` e `/navigate_to_pose` recentes/ativos;
2. registra a pose atual como origem;
3. envia uma meta relativa `5,0 m` a frente, depois do movel e antes do
   estreitamento;
4. aguarda `2,0 s` depois de `SUCCEEDED`;
5. envia a pose registrada como meta de retorno;
6. conclui somente se as duas acoes retornarem `SUCCEEDED`.

Se um sensor atrasar, uma meta falhar ou o limite de `180 s` for excedido, a
meta ativa e cancelada e a outra etapa nao e iniciada. Nao envie metas pelo
RViz enquanto essa sequencia estiver ativa.

Iniciar:

```bash
ros2 service call /round_trip/start std_srvs/srv/Trigger "{}"
```

Consultar sem interferir no movimento:

```bash
ros2 service call /round_trip/status std_srvs/srv/Trigger "{}"
```

Cancelar:

```bash
ros2 service call /round_trip/cancel std_srvs/srv/Trigger "{}"
```

Os parametros do percurso ficam em `config/ambiente_fisico.yaml`, no bloco
`round_trip_test`. A origem nunca e fixa: ela e registrada novamente em cada
comando de inicio.

## Diagnostico do controlador local

Para reproduzir um bloqueio perto de obstaculos sem alterar o movimento, use:

```bash
export ROS_DOMAIN_ID=42
ros2 launch robo_simulation simulation.launch.py \
  profile:=odom \
  controller:=dwb \
  rviz:=true \
  diagnostics:=true \
  navigation_debug:=true
```

Esse modo publica as avaliacoes do DWB e registra uma linha `DWB AVALIACAO`
por segundo. Cada linha informa quantidade de trajetorias validas e rejeitadas,
comando escolhido, maiores custos e principais motivos de rejeicao. Use apenas
em testes curtos, pois as publicacoes detalhadas consomem mais CPU.

## Geometria de seguranca

- o costmap local verifica o footprint retangular de `0,60 x 0,68 m`, com
  `0,02 m` de padding;
- o NavFn global usa `robot_radius: 0.49`, que envolve esse retangulo acolchoado
  em qualquer orientacao;
- a inflacao de `0,60 m` desestimula rotas tangenciando obstaculos;
- a colisao do simulador usa o mesmo retangulo orientado do costmap local.

Assim, uma rota global aceita sempre deixa espaco geometrico para o controlador
local verificar translacao e rotacao. Passagens menores podem ser corretamente
recusadas pelo planejador, em vez de gerar uma rota que trava durante a execucao.

## Segundo gate: SLAM e Nav2

Encerre o primeiro launch e execute:

```bash
export ROS_DOMAIN_ID=42
ros2 launch robo_simulation simulation.launch.py \
  profile:=slam \
  controller:=dwb \
  rviz:=true \
  diagnostics:=false
```

O mundo tem uma sala de 6 m por 6 m e tres obstaculos. Suas dimensoes podem ser
alteradas em `config/simulation.yaml`.

## Reproducao controlada das falhas

Salto de odometria de 0,60 m/s:

```bash
export ROS_DOMAIN_ID=42
ros2 service call \
  /simulation/inject_odom_spike \
  std_srvs/srv/Trigger \
  "{}"
```

Interromper e restabelecer `/wheel_speeds`:

```bash
ros2 service call /simulation/set_wheel_dropout std_srvs/srv/SetBool "{data: true}"
ros2 service call /simulation/set_wheel_dropout std_srvs/srv/SetBool "{data: false}"
```

Atrasar e normalizar os timestamps do LiDAR:

```bash
ros2 service call /simulation/set_scan_delay std_srvs/srv/SetBool "{data: true}"
ros2 service call /simulation/set_scan_delay std_srvs/srv/SetBool "{data: false}"
```

O salto deve acionar a protecao `MAPA PROTEGIDO`, exatamente como no teste
fisico. Para uma nova sessao limpa, encerre e reinicie o launch.

## Limites do modelo

Este primeiro ambiente valida topicos, TF, odometria, filtros, SLAM, costmaps,
Nav2, footprint orientado e protecoes. Ele nao reproduz aderencia das rodas,
flexao mecanica, interferencia optica ou falhas da comunicacao serial. Esses
itens continuam dependendo de testes fisicos posteriores.
