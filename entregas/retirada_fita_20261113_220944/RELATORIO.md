# Remoção de fita observada com robô parado — 13/11/2026

## Comportamento

Usuário quer retirar a parede quando retirar a fita, mas esclareceu que apagar
paredes enquanto o robô se afasta seria indesejável. Interpretação explicitada:
remover após alguns segundos apenas parado e com o trecho na região visível.
Não foi implementado TTL global nem expiração fora do campo da câmera.

Marcação preserva três observações compatíveis. Remoção exige:

- Odometrias recentes (até 0,5 s), velocidade linear <0,01 m/s e angular <0,02 rad/s.
- Um segundo parado antes de começar a aceitar ausência como evidência.
- Campo visível métrico no timestamp da imagem, transformado com TF exato.
- Extremos do segmento dentro do polígono observado (tolerância de borda 1 cm).
- Dois segundos de ausência contínua em ao menos seis imagens distintas.

Detecção compatível, trecho fora da imagem, percepção inválida, intervalo maior
que 0,5 s, odom antiga, movimento ou variação acumulada de TF >2 cm/1 grau reiniciam
a contagem de ausência. TF brevemente atrasado é aguardado na fila existente,
sem trocar pelo TF mais recente e sem consumir timestamp antes da transformação.
Quadros expirados não contam e interrompem a evidência de ausência.

Imagem escura ou sem textura não fornece polígono observado. Uma máscara da garra
configurada também desabilita evidência de remoção, para não declarar chão que
ficou oculto. No ensaio atual não há máscara. Não há classificação semântica de
chão/oclusores: objeto claro cobrindo a fita pode produzir ausência visual; ensaiar
com chão desobstruído. Não foi prometida distinção geral entre oclusão e retirada.

## Implementação e subida

visible_retirement.py contém suporte observado e temporização de ausência.
node.py publica observed_ground_base_link_m apenas com calibração/resolução
corretas e percepção válida. keepout_node.py usa odom, TF e evidência atual para
retirar segmentos e republicar a máscara. Default do componente continua false
para compatibilidade; terminal 11 opta explicitamente por true.

Pacote compilado isoladamente em build/retirada_fita_20261113 e
install_retirada_fita_20261113. Terminais 08/11 selecionam essa instalação.
Novo observation_tape.launch.py permite carregar apenas visão/keepout, sem subir
ou reiniciar controladores Nav2 ou base.

Foram encerrados apenas os dois processos anteriores virtual_wall/tape_keepout.
Nova janela “Fita - remocao observada e parado” iniciou os substitutos. A memória
anterior de keepout foi reiniciada na troca e reobservada; snapshots não foram
tratados como geometrias medidas. Não foram publicados goals/velocidades pelo
agente. A inspeção de status não observou actions ativas antes da troca.
Servidores Nav2, hardware, SLAM e odometria permaneceram os mesmos.

## Verificação

- 61 testes passaram sem skips, incluindo 13 novos testes da retirada e regras
  de persistência; suite cobre também visão, calibração e rastreio experimental.
- Primeiro ensaio ROS de temporização usava timestamps futuros por arredondamento
  de float; corrigido no teste para simular chegada 1 ms após captura. Nenhum
  requisito de idade foi relaxado no código operacional.
- Teste de TF atrasado comprova que a fila permite retirada depois de recuperar
  o TF no timestamp exato, sem zerar a contagem a cada atraso transitório normal.
- live_retirement.json: remove_visible_missing=true, timeout=2 s, mínimo=6;
  observações base_link, polígono atual, máscara da garra ausente e odom recente
  com velocidades zeradas. A máscara tinha 39 células letais na amostra.
- visao_keepout.log registra confirmações e remoções computadas em execução;
  não prova sozinho que cada evento correspondeu a uma retirada física real.
- supervisor_apos_visao.json reconfirma observar, principal=true, heartbeat,
  serviço e árbitro como único publisher de /cmd_vel_nav.
- verificar_filtro_real.py iniciou somente costmap no domínio isolado 171,
  sem hardware/controladores. Resultado isolated_filter_removal.json: 24 células
  letais e 220 infladas antes, zero de ambas após máscara vazia. Não limpou os
  costmaps operacionais nem desabilitou LiDAR. Processos isolados encerrados.
- Duas tentativas iniciais do teste isolado falharam no setup (array YAML vazio
  sem tipo e descoberta incluindo tópico de debug static_layer); logs preservados.
  Teste final usa camada estática livre e seleciona o tópico costmap correto.

O mecanismo de atualização foi conferido também no código oficial Jazzy:
[KeepoutFilter](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/plugins/costmap_filters/keepout_filter.cpp)
atualiza os limites quando recebe máscara nova; o
[LayeredCostmap](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_costmap_2d/src/layered_costmap.cpp)
recompõe a janela de camadas antes de aplicar os filtros. Resultado de remoção
foi medido no plugin real, não inferido apenas dessas fontes.

## Próximo ensaio físico

Com robô parado e fita visível, confirmar a marcação no RViz. Retirar a fita sem
encobrir o chão e esperar cerca de 2 s (mais 1 s se acabou de parar). Conferir
máscara e ambos os costmaps. Durante deslocamento ou quando o trecho sair da
imagem, ele deve permanecer em memória. Não foi realizado movimento pelo agente.

## Rollback

Encerrar somente a nova janela de visão/keepout antes de restaurar arquivos em
backup/ na mesma árvore de Robo-WORK. Inclui node.py, keepout_node.py, launch
operacional, setup.py, terminais 08/11 e NAV2.md. Scripts antigos voltam a apontar
para install_camera_nav2_20261113, preservada. Arquivos novos podem permanecer
sem uso. Para voltar à percepção anterior com Nav2 já ativo, executar seus dois
nós da instalação anterior sem iniciar outra navegação. Nenhum arquivo de
robo_jazzy_ws, mapa salvo, configuração LiDAR ou CM foi editado nesta rodada.
