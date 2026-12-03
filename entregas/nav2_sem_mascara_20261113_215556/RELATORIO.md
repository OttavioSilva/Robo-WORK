# Teste Nav2 com fita, sem máscara da garra — 13/11/2026

## Pedido e alteração

Usuário decidiu posicionar a garra fora da observação para mapear a fita e pediu
retirada da máscara fixa antes de testar Nav2. Terminais 08/11 não carregam
self_mask_file. Referências/calibração ampliada e algoritmos de fita preservados.
Não ativado protótipo dinâmico. Recorte inferior ROI continua igual.

Corrigido preflight para verificar /scan_front, produzido pela base: /scan_nav
só é criado pelo filtro corporal do launch Nav2 e não pode ser pré-condição de
inicialização desse mesmo launch. Checagens de mapa, odom recente, TF e ausência
de navegação concorrente continuam presentes. Backup preservado.

## Subida real autorizada

Não havia base/mapa/Nav2 ativos na descoberta persistente inicial. Subida em
sequência pelos scripts existentes: hardware (três mensagens IMU confirmadas),
LiDAR/odom (oito scans e três odoms confirmados), SLAM mapping padrão e preflight
de mapa/TF. Mapa novo na posição atual; não carregou START, não regravou mapas
salvos, não alterou parâmetros de mapping ou fontes de robo_jazzy_ws.

Em seguida terminal 11 iniciou visão métrica + tape_keepout + Nav2 principal,
supervisor observar e BT principal. Logs: hardware.log, lidar.log, odometria.log,
mapa.log e nav2.log. Não houve goal, publicação de velocidade ou movimentação
do braço comandada pelo agente nesta preparação.

## Conferências de execução

- supervisor_ativo.json: principal=true, observar, serviço disponível, heartbeat
  e exatamente um publisher /cmd_vel_nav, do árbitro, estáveis por 1,5 s.
- nav2_fita_ativo.json: self_mask_file vazio; calibração ampliada correta;
  KeepoutFilter habilitado e inflação presentes em ambos os costmaps;
  bt_navigator ativo; observações métricas em base_link.
- keepout_overlap.json: 121/121 células da máscara letais no costmap global em
  map e 121/121 no local em odom, após transformação TF. Amostra estática apenas.
- Quatro segmentos haviam sido confirmados até a coleta de logs; memória é
  cumulativa, não remove automaticamente posições anteriores se a fita for movida.
- Foco automático conferido desligado. Scripts passam bash -n e validação offline.
- RViz teste exibe máscara, costmaps e /plan. Ferramenta SetGoal publica em
  /goal_pose_alinhado, copiada da configuração existente do usuário. Nenhum goal
  foi enviado pelo agente; planejamento/controle em movimento continuam pendentes.

## Operação e limites

A garra precisa ficar fora do chão observado durante aquisição da fita, conforme
escolha do usuário. Sem máscara, partes vermelhas do próprio robô podem ser
classificadas como fita se reaparecerem. Parede confirmada persiste fora da câmera.
As rotinas especiais externas ao Nav2 ainda não consultam esses costmaps.

Para repetir visualização: terminal 11 --rviz. Preparação não autoriza movimento
concorrente nem controle fora do árbitro. Novos goals pela interface alinhada.

## Rollback

Encerrar pelos terminais os processos iniciados nesta rodada antes de restaurar
arquivos. Não interromper outros processos. backup/ contém terminais 08/11,
conferir_base_fita.py e NAV2.md anteriores. Restaurar sua árvore relativa em
Robo-WORK volta a seleção de máscara fixa. Novo tape_nav2_test.rviz pode permanecer
sem ser utilizado. Protótipo dinâmico, calibrações e instalações anteriores foram
preservados; nenhum backup foi apagado.
