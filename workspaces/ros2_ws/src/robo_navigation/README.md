# Navegacao Nav2

Configuracao Nav2 Jazzy para a base mecanum. O DWB que concluiu o teste de ida
e retorno permanece como controlador padrao. Um perfil MPPI omnidirecional
separado pode ser selecionado somente de forma explicita na simulacao. O
controle usa /scan_front para marcar obstaculos e /scan_front_clear para limpar
celulas antigas. O footprint completo e uma cadeia unica de velocidade:

controller_server -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel.

Os Behavior Trees personalizados de NavigateToPose e NavigateThroughPoses
recalculam o caminho a 1 Hz e nao executam Spin, BackUp ou limpeza automatica
de costmap. Se o planejamento ou o controle falhar, a meta e abortada e o
robo para.

## Perfis

- navigation.launch.py: alias seguro do perfil odom.
- navigation_odom.launch.py: diagnostico sem mapa; ambos os costmaps sao
  moveis e usam odom.
- navigation_slam.launch.py: uso com SLAM ativo; costmap local em odom e
  costmap global movel de 8 m x 8 m em map. A camada estatica continua usando
  o mapa do SLAM, mas a janela movel mantem base_link dentro dos limites mesmo
  quando o mapa frontal comeca na origem do LiDAR.
- navigation_debug.launch.py: mesmo perfil odom, mas publica as 175
  alternativas do DWB para diagnostico. Nao usar durante a competicao.
- decision_view.launch.py: inicia apenas o monitor visual e o RViz preparado;
  nao inicia uma segunda instancia do Nav2.

    ros2 launch robo_navigation navigation_odom.launch.py

Somente depois de validar o SLAM:

    ros2 launch robo_navigation navigation_slam.launch.py

## MPPI opcional na simulacao

O arquivo `nav2_mppi.yaml` usa o plugin MPPI 1.3.12 com modelo `Omni`. Ele
amostra sequencias de comandos por 8 s, permite velocidade lateral nos dois
sentidos, proibe marcha longitudinal de re e verifica o footprint retangular
completo. O `PathAlignCritic` deixa de prender a base aos pontos bloqueados da
rota quando um obstaculo ocupa uma parte relevante dela.

O MPPI nao substitui silenciosamente o DWB. Ele e selecionado pelo launch da
simulacao com `controller:=mppi`; os launches fisicos continuam usando DWB ate
o perfil experimental passar pelos gates virtuais. `navigation_debug` e
exclusivo do DWB e deve permanecer `false` durante o teste MPPI.

## Geometria global e local

O NavFn global trata a base como um circulo de raio `0,49 m`. Esse valor e
maior que o raio circunscrito de `0,482 m` do footprint retangular acolchoado,
portanto qualquer rota global aceita possui espaco para a base assumir qualquer
orientacao. O campo inflado termina em `0,60 m` para afastar a rota dos
obstaculos quando houver espaco disponivel.

O costmap local, o DWB e o MPPI usam o retangulo real de `0,60 x 0,68 m` com
`0,02 m` de padding. Essa separacao e deliberada: o global e conservador e o
controlador local preserva a geometria exata durante o movimento.

## Diagnostico visual de movimento

Com bridge, LiDAR e localizacao ativos, use em terminais separados:

    ros2 launch robo_navigation navigation_debug.launch.py

    ros2 launch robo_navigation decision_view.launch.py

Feche qualquer outro RViz antes de abrir decision_view. A tela mostra:

- azul: rota global em /plan;
- ciano: trecho global transformado para o controlador;
- verde: trajetoria local escolhida;
- leque verde/vermelho/preto: alternativas avaliadas pelo DWB;
- branco: caminho realmente medido em /odom;
- seta azul: /cmd_vel_nav antes do suavizador;
- seta rosa: /cmd_vel entregue a ponte;
- marcadores ORIGEM/RETORNO e META.

A origem e registrada quando decision_monitor recebe a primeira odometria.
Para apagar a trilha e registrar uma nova origem:

    ros2 service call /debug/reset_trace std_srvs/srv/Trigger "{}"

O modo normal desliga as avaliacoes detalhadas do DWB para reduzir consumo de
CPU. O modo debug deve ser usado somente durante testes curtos.

## Alinhamento antes do deslocamento

O FollowPath usa o RotationShimController como uma camada diante do DWB. Se a
direcao inicial da rota diferir mais de 0,70 rad (aproximadamente 40 graus) da
frente fisica do robo, ele gira no proprio eixo a 0,15 rad/s ate se alinhar.
Esse alinhamento com a rota ocorre somente uma vez por meta; os caminhos
recalculados a 1 Hz nao reiniciam o giro. So entao o DWB mecanum assume o
caminho.

Isso evita que uma meta de retorno seja executada como um deslocamento lateral
longo. O movimento lateral continua disponivel para correcoes e trajetos com
pequeno desalinhamento. A marcha a re longitudinal continua bloqueada, pois nao
ha cobertura traseira do LiDAR.

O `PoseProgressChecker` reconhece como progresso tanto um deslocamento de
`0,05 m` quanto uma rotacao de `0,05 rad`. Assim, um alinhamento valido no
proprio eixo renova o temporizador; se o robo realmente ficar imovel, a meta e
abortada apos `10 s`.

Quando entra na tolerancia XY, o Rotation Shim assume diretamente o yaw da
meta. Isso evita uma disputa entre a orientacao final e a direcao do ultimo
segmento do NavFn, que se torna instavel quando seu comprimento tende a zero.

Os Behavior Trees informam explicitamente `general_goal_checker` e
`progress_checker` ao `FollowPath`, evitando a selecao implicita dos plugins.
Uma nova meta preempta a anterior: aguarde a acao mostrar `SUCCEEDED` antes de
enviar a meta de retorno.

No RViz de decisao, enquanto o shim estiver no comando, o resumo amarelo
exibira `ROTATION SHIM: alinhamento angular`. A avaliacao de candidatos do DWB
reaparece depois da entrega do controle.

## Obstaculos dinamicos

A ObstacleLayer recebe duas fontes do mesmo LiDAR:

- scan_mark: /scan_front, marking=true e clearing=false;
- scan_clear: /scan_front_clear, marking=false e clearing=true.

O scan de limpeza possui quatro vezes mais amostras angulares. Ele reduz os
residuos de objetos removidos sem temporizador de limpeza global e sem apagar
o espaco oculto atras de uma medicao finita.

Nunca execute robo_autonomy junto com Nav2.
