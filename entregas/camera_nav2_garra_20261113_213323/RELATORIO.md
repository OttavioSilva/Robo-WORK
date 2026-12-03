# Câmera ampliada, garra e Nav2 principal — 13/11/2026

## Resultado

Calibração nova: `src/robo_virtual_wall/calibration/front_base_link_expanded_validated_20261113.json`.
13 referências medidas; 3 verificações independentes com erros 1,26 / 0,55 / 1,05 cm.
O resíduo máximo de ajuste é 2,40 cm; não equivale a precisão certificada de toda a região.
Origem frontal +0,365 m em base_link, preservando a medida confirmada em 06/11.
Foco automático desligado nesta sessão, sem alterar manualmente a posição de foco.

Máscara poligonal do próprio robô em `config/self_mask_20261113.json`, resolução
estrita 640x480. Remove garra antes do blur/HSV, reaplica no HSV/máscara/morfologia
e separa eixos que atravessariam a região ocultada. Contorno magenta na imagem.
Pose fixa observada; não acompanha movimento do braço. Não oferece percepção do
chão oculto. Objetos vermelhos externos continuam sujeitos ao detector normal.

Integração atualizada no launch operacional de visão e no terminal 11:
overlay principal, flags explícitas principal/observar, BT principal, calibração
nova e máscara da garra. Dois costmaps recebem somente filtros de fita e inflação.
Não modifica fontes nem instalação operacional de robo_navigation. Nenhum comando
de movimento, goal, SLAM ou hardware iniciado por esta entrega.

## Validação

- 38 testes de visão, máscara, projeção, mapa, configuração e seleção de pontos passaram.
- 3 testes ROS do adaptador passaram em domínio isolado 137, com TF simulado.
- A primeira tentativa de testes ROS sobrescreveu PYTHONPATH e foi skipped; não foi
  considerada sucesso. Execução corrigida preservou PYTHONPATH ROS e passou 3/3.
- Compilação isolada do pacote de visão concluída: `build/camera_nav2_20261113` e
  `install_camera_nav2_20261113`. Primeira tentativa descobriu backup como pacote
  duplicado; COLCON_IGNORE na entrega e --base-paths src corrigiram a descoberta.
- Script 11 --validar passou usando o pacote instalado e overlay principal.
- Capturas reais de 20:25 e 21:30: uma falsa fita da garra antes, zero depois.
  Fita sintética no chão fora da máscara continua sendo detectada.
- Preflight ROS somente leitura no domínio 0: mapa ausente, odom/scan recentes
  ausentes, TF map/base recente ausente. Nav2 não foi iniciado. O teste estático
  com plugins/costmaps reais e a checagem do árbitro continuam pendentes.
- Câmera reiniciada sozinha com máscara; 30 mensagens recebidas com uma fita real visível acima da garra, segmento exemplo (309,47)–(315,157), sem atravessar a máscara. Evidências em vision_live.json e vision_live_screen.png. Não era uma cena sem fita.

## Operação

Somente conferir arquivos: `bash ~/Robo-WORK/terminais/11-ativar-fita-nav2.sh --validar`.
Com base/localização já disponíveis e instância anterior de navegação encerrada,
abrir o terminal com o mesmo comando sem --validar. Não inicia outra base.
O script recusa iniciar quando falta base/TF ou há navegação ativa.
Após subir, usar o verificador persistente existente do supervisor e conferir
filtros e máscara nos costmaps global/local. Não inferir perfil pelo lifecycle.
As rotinas de alinhamento/recovery externas ao Nav2 ainda não consultam a máscara.

## Rollback

Encerrar somente a integração/câmera desta entrega antes de restaurar arquivos.
Os originais, inclusive untracked, estão em `backup/` com a mesma árvore de
`~/Robo-WORK`. Copiar de volta os sete arquivos preservados (node.py, dois launches,
setup.py, NAV2.md, terminais 08 e 11). Nenhum arquivo de robo_jazzy_ws foi editado.
Os scripts anteriores voltam a apontar para a instalação anterior, que foi preservada.
Arquivos novos/instalação isolada podem permanecer; não apagar backups.
Para restaurar especificamente o foco automático: consultar o registro
`camera_captures/camera-controls-before-focus-lock-20261113_212350.json`.
Religar autofocus invalida a suposição de foco fixo desta calibração.
