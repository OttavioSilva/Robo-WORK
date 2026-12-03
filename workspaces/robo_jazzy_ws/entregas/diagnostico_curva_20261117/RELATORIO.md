# Retomada e diagnóstico — 17/11/2026

Implementado `ferramentas/gravar_diagnostico_curva.py`: gravação direta com SequentialWriter sqlite3 e subscrições raw, descoberta periódica de tópicos, QoS compatível, fechamento em Ctrl+C/tempo limite e releitura/deserialização de todas as mensagens. Grava scans, TF estático/dinâmico, mapa/costmaps, polígonos/estado CM, comandos, diagnósticos, rosout e status de actions. Não publica nem cancela pedidos.

O teste final `/home/marcos/bags/verificacao_gravador_20261117_v4` passou com TF estático, mapa, scans recentes e contagens idênticas na releitura. `verificacao.json` registra integridade, tópicos ausentes e sensores vencidos; falha retorna código 2. Testes v1–v3 estão preservados, incluindo erro inicial de conversão QoS e a ausência de TF estático resolvida usando reliability compatível. Status de actions não tiveram mensagens neste teste parado; rosbag2 avisou sobre a definição dessas mensagens, mas os tipos estão instalados. Estado CM/comandos Nav2 dependem de atividade e não foram publicados artificialmente para encher o bag.

Parâmetros reais capturados individualmente: `nav2_principal=false`, `FollowPath.sim_time=1.5`, `giro_abertura=true`, além de 130 parâmetros do CM. Não usar dump com parâmetro não inicializado.

Captura parada em `captura_085330`: pose (0.053,0.293), yaw 1.25°. Referência laser (0.330,0.005,0). Comparada ao START (0.018,-0.007), diferença lateral ~30 cm; isso não determina a posição em relação à marca física no piso. A análise original dos scans em `../referencia_start_20261116/RESULTADO_START.md` já estava concluída e supera a pendência antiga do RETOMADA.

Costmap global: 4053 células letais, 3924 sobre mapa ocupado, 120 sobre mapa livre, 9 sobre desconhecido/intermediário. Zero pontos candidatos nos polígonos left/right/diagonais/stopped na captura parada, tanto no scan frontal quanto no nav. Todos os pontos nav têm um ponto frontal a até 3 cm nesta captura. Isso não prova ausência de memória ou bloqueio durante a curva. Comparação entre scans separados por ~12 ms; não é replay do algoritmo temporal do CM.

Hardware: ponte reconectada, IMU e scans voltaram durante esta sessão. Diagnóstico indicou LiDAR 360 RPM/6 Hz e contadores de erros de comunicação acumulados; faltaria medir deltas em movimento. A afirmação intermediária de decodificador separado ausente estava errada: `hardware_bridge_node.cpp` publica scan_raw diretamente, e nenhum decodificador adicional foi iniciado. Câmera externa XIFT continua ausente; câmera interna não a substitui. Nav2 continua avisando sobre máscara keepout ausente. Não foi removido filtro ou alterado limite para silenciar aviso.

Para gravar um ensaio: `bash /home/marcos/robo_jazzy_ws/entregas/diagnostico_curva_20261117/gravar_curva.sh`. Duração máxima 10 minutos; Ctrl+C fecha e verifica. Se quiser gravar novamente, o destino usa data/hora; destinos existentes são recusados. O gravador é passivo.

Continua pendente reproduzir a curva lateral de retorno e validar a volta completa. Sem bag dessa falha não há evidência para alterar recuo/pulsos, apagar ocupação, eliminar memória ou reduzir CM. Não foram enviados goals/velocidades, alterados START/WS, reiniciados Nav2/SLAM ou modificada lógica de controle nesta rodada. Posição física inicial e trajeto do ensaio precisam ser estabelecidos antes de movimento automático.

Rollback: ferramenta e wrapper são novos e não modificam controle. Encerrar apenas o terminal de gravação restaura o estado operacional anterior. Backups de revisões da ferramenta em `backup/`; evidências anteriores preservadas.
