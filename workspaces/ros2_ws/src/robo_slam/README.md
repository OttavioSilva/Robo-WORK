# Mapeamento protegido com SLAM Toolbox

O Nav2 continua recebendo `/scan_front` e `/scan_front_clear` sem atraso para
detectar e limpar obstaculos. O mapa historico recebe outro topico:
`/scan_slam_stable`.

O `slam_scan_filter` aplica duas protecoes antes do `slam_toolbox`:

- consenso temporal: um retorno precisa aparecer em pelo menos 3 de 5 scans,
  com variacao maxima de 0,12 m em torno da mediana;
- guarda de odometria: saltos ou velocidades muito acima da capacidade atual
  travam a publicacao para impedir novas copias deslocadas do ambiente.

Um ponto isolado demora aproximadamente cinco scans para ser aceito. Se um
salto de odometria for detectado, o terminal mostra `MAPA PROTEGIDO` e o mapa
ja construído fica congelado. Isso e intencional: o filtro nao tenta adivinhar
uma pose correta.

## Executar

Antes deste launch, devem estar ativos a ponte, o filtro do LiDAR e a
localizacao:

    ros2 launch robo_slam mapping.launch.py

Verifique os dois topicos:

    ros2 topic info /scan_front
    ros2 topic info /scan_slam_stable
    timeout 10 ros2 topic hz /scan_slam_stable

O segundo topico comeca somente depois de oito amostras normais de `/odom` e
cinco scans para formar o primeiro consenso.

## Guarda travada

Se aparecer `MAPA PROTEGIDO`, pare a navegacao. Corrija a causa da odometria e
inicie uma nova sessao de mapeamento. Para um falso positivo comprovado, a
guarda pode ser rearmada manualmente:

    ros2 service call /slam_scan_filter/reset_guard std_srvs/srv/Trigger {}

Nao use esse comando para continuar um mapa depois de a pose ter realmente
mudado: isso pode voltar a duplicar o ambiente.

## Limites

Este filtro impede que o SLAM grave scans associados a saltos detectados, mas
nao corrige `/odom`, TF nem a navegacao. O diagnostico de 25/08/2026 mostrou
saltos de ate 2,579 m com comandos muito pequenos. Antes de liberar o robo no
chao, os pulsos por volta, o raio de roda e a escala dos quatro encoders devem
corresponder ao hardware instalado.

O TF do LiDAR pertence ao pacote `robo_lidar`; este pacote nao publica uma
segunda copia da transformacao. O fechamento de loop inicia desligado. No
RViz, use `map` como Fixed Frame somente quando o SLAM estiver ativo. Nunca
execute duas instancias de `slam_toolbox`.
