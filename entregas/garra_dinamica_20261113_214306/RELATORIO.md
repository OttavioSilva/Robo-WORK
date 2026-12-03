# Garra dinâmica por imagem — protótipo 13/11/2026

## Implementação

`robo_virtual_wall/dynamic_self_mask.py` acompanha três partes separadas, por
aparência SIFT na aquisição/reconhecimento e fluxo óptico LK com consistência
de ida/volta entre quadros. Ajuste afim parcial robusto por peça, reancoragem
periódica, mínimo de detalhes distribuídos, limites geométricos e âncora da base.
Máscara é a união dos polígonos atuais com margem de 5 pixels. Não usa vermelho
sozinho para identificar o braço. A referência atual tem regiões específicas de
detalhes visuais dentro das peças, excluindo a fita real adjacente.

O nó aplica a máscara antes do blur/HSV, reaplica após a união e corta eixos
que atravessariam o próprio robô. Sem reconhecimento completo, suspende todas
as detecções, publica `perception_valid=false`, retira `metric_frame` e envia
DELETEALL nos marcadores instantâneos. Não publica velocidades, não solicita
autoridade e não controla o braço. Perda da visão não é parada de hardware;
as paredes já confirmadas no keepout permanecem.

Novos parâmetros: `self_mask_mode=static|dynamic`, preservando o modo static como
default do nó e dos launches. Terminal 08 seleciona dynamic na prévia da câmera
e permite `--pane camera static`. Terminal 11 não foi alterado: continua na
instalação estática anterior, sem promover o protótipo ao Nav2.

## Evidências

- Suíte completa: 48/48 passou, sem skips, com ROS Jazzy carregado.
- Testes incluem referências reais, deslocamentos e extensão sintéticos,
  movimentos diferentes dos dois lados, fita externa preservada, imagem só de
  fita incapaz de inicializar a garra, perda/retorno e resolução incompatível.
- Adaptador ROS isolado (domínio 138) comprova que perda do rastreio elimina
  detecções, frame métrico e marcadores. Demais testes ROS usam domínio 137.
- A primeira aquisição ao vivo falhou com referência de 21:30: pose real já
  estava diferente. live_initial.json registra 0/30 quadros válidos e zero
  detecções; não foi reportado como sucesso.
- Captura atual feita pela tecla R da janela (sem comando físico):
  camera_captures/raw-20261113-214854-323472.png. Referência atual e polígonos por
  parte cadastrados explicitamente; a máscara não está presa a esses pixels
  durante o rastreio, mas a aparência aprendida tem alcance limitado.
- Com referência atual: live_current_reference.json, 40/40 quadros válidos em
  2,85 s de coleta, uma fita real ainda detectada. Último estado: 13, 6 e 43
  detalhes associados respectivamente às três partes. Amostra estacionária.
- Compilação isolada em build/garra_dinamica_20261113 e
  install_garra_dinamica_20261113; câmera recarregada com essa instalação.
- Nenhum Nav2, hardware ou movimento do braço foi iniciado nesta rodada.

## Limites e próximo ensaio

Modelos locais rígidos não representam toda deformação/articulação possível.
Oclusões, partes lisas, desfoque e grandes mudanças de aparência podem interromper
o rastreio. A primeira falha de aquisição demonstra essa limitação na prática.
Não é reconhecimento semântico treinado nem garantia de que todos os pixels da
garra estejam cobertos. Não inferir sucesso em movimento a partir de translações
sintéticas ou da amostra parada.

Com robô parado, operador deve mover lentamente um eixo por vez: abrir/fechar,
estender/retrair, lateral. Conferir contorno nas partes, estado RASTREANDO e fita
externa preservada. Salvar R em cada posição inclui o estado no JSON. Ensaiar
oclusão/perda e recuperação antes de considerar Nav2. Câmera/foco/calibração do
chão devem permanecer fixos. Nenhum resultado físico foi antecipado.

## Rollback

Para voltar à máscara fixa na prévia, fechar a janela dinâmica com q e executar:
`bash ~/Robo-WORK/terminais/08-validar-fita.sh --pane camera static`.
Para restaurar a versão anterior integral, encerrar só a câmera desta entrega e
restaurar os oito arquivos preservados em backup/ na mesma árvore de Robo-WORK.
Terminal 08 então volta a selecionar install_camera_nav2_20261113, preservada.
Nenhum arquivo de robo_jazzy_ws foi modificado; não apagar as instalações ou backups.

## Desativado a pedido do usuário

Usuário relatou sucesso em apenas uma posição e solicitou abortar a ideia por ora.
Teste físico de movimentação não foi aprovado; amostra parada não comprova rastreio articulado.
Processo dinâmico encerrado e terminal 08 restaurado da cópia anterior, voltando
à instalação e máscara fixas. Protótipo e evidências preservados, sem promoção ao Nav2.
