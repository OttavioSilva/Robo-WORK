# Teste físico direto do Nav2

Este pacote repete no robô real o ensaio aprovado no Gazebo: alvo a 5,00 m,
pausa e retorno automático. O percurso completo começa com um único comando.

O nó `physical_nav_test` nunca publica `/cmd_vel`. Ele envia apenas metas
`NavigateToPose`; toda velocidade continua passando por:

```text
controller_server -> /cmd_vel_nav -> velocity_smoother
                  -> collision_monitor -> /cmd_vel -> base_bridge
```

Nenhum movimento começa ao abrir o launch. Ao receber `start`, o nó verifica
automaticamente as condições, registra a origem e envia a meta de ida.

Nesta versão, `/odom` é medida pelo alinhamento de scans consecutivos do LiDAR.
O comando de velocidade serve apenas como estimativa entre dois scans e os
encoders não entram no cálculo. Uma perda isolada do alinhamento é tolerada
por até 2 s para permitir uma nova correspondência. Sem recuperação nesse
intervalo, a meta é cancelada automaticamente.

O perfil físico também acrescenta o `VelocityDeadbandCritic` ao MPPI. Ele
penaliza somente `vx` entre zero e 0,03 m/s, faixa que produziu PWM zero no
primeiro ensaio real. Isso não força movimento: sem meta, ao chegar à meta ou
quando o monitor de colisão bloquear a saída, o comando final continua zero.
Os perfis usados no Gazebo não são alterados.

No ensaio físico, o filtro que alimenta o SLAM não trava mais definitivamente
por uma única correção da odometria. Ele pausa, aguarda oito amostras estáveis
e retoma sozinho. Saltos grandes continuam fora do mapa e a navegação ainda é
cancelada se a localização por LiDAR permanecer inválida.

As transformações do Nav2 aceitam até 2,0 s de atraso transitório durante essa
recuperação. O gate físico aceita até 2,5 s e cancela atrasos persistentes. O
monitor de colisão continua usando `/scan_front` recente, independentemente do
TF global.

## Proteções automáticas

Uma meta só é aceita quando:

- firmware físico parado responde `base_status=259`;
- os quatro valores de `/motor_pwm` são zero;
- `/scan_front`, `/odom`, `/map` e `map -> base_link` estão recentes;
- `/lidar_odometry/valid` confirma correspondências recentes aceitas;
- os cinco nós lifecycle do Nav2 estão `active`;
- somente `collision_monitor` publica `/cmd_vel`;
- `base_bridge` e `odometry_node` assinam `/cmd_vel`;
- não há `/clock`, Gazebo ou simulador cinemático ativos;
- não existe outra meta Nav2 em execução.

Durante o movimento, atraso de LiDAR, odometria, base, perda do TF global ou
mudança da assinatura do firmware solicita cancelamento da meta.
O status normal em movimento é `258`; a diferença é apenas o bit do watchdog.

## Comando principal

```bash
ros2 service call /physical_nav/start std_srvs/srv/Trigger "{}"
```

Não é necessário executar `preflight`, `arm` ou o percurso de 0,50 m.

## Serviços auxiliares

- `/physical_nav/preflight`: verificação manual opcional;
- `/physical_nav/arm`: registro manual opcional da origem;
- `/physical_nav/start_short`: ensaio opcional de 0,50 m;
- `/physical_nav/start`: ida e volta de 5,00 m;
- `/physical_nav/start_full`: alias de `start`;
- `/physical_nav/cancel`: cancela a meta ativa;
- `/physical_nav/status`: estado e distância restante.
