# Retornos falsos à frente — 17/11, 11:43

Confirmação física do usuário: não há objeto à frente a pelo menos 6 m. A captura mostra retornos em -6..+6 graus, a 2,38..2,50 m do laser. O raio 0° tem mediana 2,465 m e retorno finito em 113/113 scans frontais no bag de 20 segundos. Em +4°, mediana 2,387 m; +6°, 2,401 m. Não são eventos isolados.

Eles já existem em `/scan_raw`. Nos pares bruto/frontal com mesmo timestamp: 707 pares de raios examinados, 704 finitos iguais; três pares sem retorno geram comparação não finita e não são divergência de distância. `/scan_front` e `/scan_nav` conservam as mesmas distâncias nesse setor. Essa sequência não é criada pela memória de ponto cego.

A projeção no mapa está perto de x=2,75..2,83 e y=-0,36..+0,15. Os pontos coincidem com a camada de obstáculos e parte está 15..40 cm distante da ocupação do mapa. O footprint e a pose do scan foram conferidos pela TF atual (base laser 0,330/0,005; pose map base ~0,034/-0,121/yaw0,23°). A captura é parada, com scans separados por milissegundos; não é reconstrução temporal exata de cada atualização do costmap. A inflação configurada é 0,55 m. Limpar costmap só remove a marca até os próximos scans a reporem.

Distinguir: `scan_raw` é o scan ROS já decodificado pelo Mega/ponte, não o pacote nativo do LiDAR. Está comprovado que a origem é anterior aos filtros ROS para essa sequência; não está comprovado se o problema nasce na leitura física, numa reflexão/montagem ou na agregação/decodificação do firmware.

O código disponível agrega a menor distância válida em bins de 2 graus. Não há intensidades no LaserScan publicado pela ponte. Pacotes nativos em `/hardware/lidar_packets`: nenhum recebido durante 3 s. O envio nativo da variante temporal depende do modo temporal, cujo parâmetro exige reinício do processo segundo callback da ponte. Não foi alterado esse modo nem reiniciada a ponte.

Não foi criada máscara frontal nem rejeição fixa dessas distâncias. Um filtro de persistência não rejeitaria os retornos persistentes medidos e apagar o setor poderia esconder um obstáculo futuro. Próximo diagnóstico requer pacote nativo com status/qualidade e comparação com a distância física, preservando o fluxo operacional. Não houve alteração de firmware, proteções ou lógica de controle.

Evidências: `serie_raios.json`, `pontos_divergentes.json`, layers NPZ, `mapa_scans.png`; bag `/home/marcos/bags/curva_diag_20261117_114339_516739` com integridade verificada. A marcação de sensores stale nesse bag foi afetada por checagem feita após releitura; o código do gravador foi corrigido para avaliar o instante de fim de aquisição, e o teste posterior `curva_diag_20261117_114609_994926` passou sem sensores stale.
