# Log 23/11 a 28/11/2026 (competição, arena, robô)

As anotações diárias vêm da memória do projeto e dos arquivos modificados. O consolidado abaixo acrescenta os resultados medidos nos logs de 23 a 28/11.
Legenda: [ROBÔ] testado no robô real · [SIM] só simulação/offline · [?] não testado

## Consolidado dos logs de 23 a 28/11

O FINISH concentrou 28 falhas em 40 tentativas. Em 16 dessas falhas, o alinhador desistiu após 60 s sem atualização do LiDAR. No console, 66.928 de 70.801 mensagens de erro ROS com horário e emissor identificados eram consultas de navegação a transformações de coordenadas antigas. O maior volume foi em 27/11. No treino de bancada da garra, 11 das 16 pegadas falharam.

O registro separado contém a contagem por dia, os resultados por trecho e as evidências de navegação, localização, LiDAR, USB, garra, câmera, integração e software. [Abrir relatório semanal](README.md) · [Abrir pacote de logs brutos](logs_brutos.tar.gz)

## Seg 23/11 (dia da prova)
- Garra integrada: repo ~/robo_work_teste/garra, patch `--garra` (capacidade 1, SOLTAR via /entregar_cubo), `subir_garra.sh`. [?] no robô. Logs: garra_20261123_*, completo_20261123_*.
- Parede virtual removida da subida e do Nav2 (backup em entregas/sem_parede_virtual_20261123). [?]
- Botões da prova no teleop: X=WS 10 cm, A=SH 5 cm, B=PP 15 cm (face medida pelo LiDAR), Y 2x reinicia, D-pad START/FINISH. Só com nós falsos.
- CHAO_ESQUERDA: arco fantasma à esquerda (1,25–1,59 m = LiDAR inclinado vendo o chão); corte lateral 1,5→1,15. Sobra chão na frente-esquerda 15–60°.
- SLAM_IMU_FORTE: scan matching entortava o mapa (2–22° por giro de 90°, −10° numa reta). Penalidades de ângulo, sem mapear no giro. Replay 44→19,5°; 3ª reta −10° pendente.

## Ter 24/11
- Mapa manual da arena (medidas do Fusion) + AMCL: `subir_robo.sh --manual`, `~/mapas/arena_manual`. [?] no robô. Sim: encosto de frente 7/9; FINISH 0/5; AMCL errava 40-67 cm andando.
- Garra: pose única de slot calibrada ao vivo (juntas 0,019/1,771/-0,868); slots reduzidos de 4 para 3; lado via plataforma Y. Faltam acima_slots, mostrar_apriltag e ligar pegar→guardar.
- Teleop: START_2/FINISH_2 (D-pad), teleop mais rápido, salvar_mapa copia pontos, escolher_caixa.py. [?]
- Mapeamento 13:20 perdido (Mega caiu do USB 13:35). Bugs: bloqueios_rota quebra subir_tudo; `--novo` não mapeia.
- LiDAR novo Slamtec M2M2 (ethernet 192.168.11.1): SDK + ponte própria `m2m2_bridge` (scan/map/TF) testada no note. Não integrada ao robô.

## Qua 25/11
- Planner: PLANNER_LIVRE, PASSAGEM_IMPOSSIVEL, REINSISTIR 8x, GIRO_SO_ALINHADOR (causa medida dos "No valid trajectories": 100% por RotateToGoal). Testes 6/0 + 105 OK. [SIM]
- Barreira (retângulo que fecha passagem): MEMORIA_BARREIRA, LIDAR_ANTEVER, MEMORIA_LONGA; cenários b01–b04. [SIM]
- Regra de trabalho: na sim, rodar, analisar e corrigir sem pedir confirmação.

## Qui 26/11
- Voltou ao LiDAR Delta-2D (M2M2 fica opcional, `LIDAR=m2m2`).
- Fusion+Delta (mapa pequeno): MESA2 SUCESSO 9,7-10 cm; missão completa com FINISH [ROBÔ]. Manual+Delta caixa 2: WS05 SUCESSO 10,4 cm; volta falhou (AMCL perdido, vigia reiniciou). Resposta: recuperar:=false, laser_max 3,7. Delta ficou mudo 3x após subir (power-cycle resolve).
- Nav flexível: PLANNER_LIVRE_V2, INFLACAO_MEIO, QUINA_MARGEM, RECUO_K_RODAS, RETAS_RAPIDO (3,5x), VAO_ZERO_RAPIDO. Falha WS04→WS05 = travou na quina 9x.
- Missão BMT 18:16 [ROBÔ]: nav OK até WS10 (encosto 9,1 cm); garra sem resposta 150 s. Causa: 3 pilhas da garra duplicadas + hub USB/alimentação (base e garra caíram juntas 18:22). garra.sh agora recusa duplicata.
- Noite: RECUO_FIM, GIRO_INICIO, RELOC_ESQUINA; pasta ~/MISSAO_TAREFA (ABRIR_TUDO, rodar_missao.sh grava rota); painel do robô em localhost:8095; missão resiliente (pula falhas, FINISH sempre, margem 90 s).
- Sim BTT1: t01 de 2 colisões para 7/7 OK, AMCL 9-27 cm, 681 s.

## Sex 27/11
- ROTA_PENSAR (parado replaneja antes da volta longa). Suspeita de AMCL perdido (pose saltou 2,65,6,88 → 0,9,1,19).
- RETAS_ESPACADAS: WS09→WS10 SUCESSO 10 cm [ROBÔ]; RELOC_SCAN corrigiu 24 cm com encaixe baixo (suspeito).
- Missão 11:21 perdeu-se WS10→WS9; LOCALIZAR (acha posição pelo LiDAR, gira na dúvida) criado, não confirmado.
- Causa do "LiDAR se perde": Mega mudo 60-160 s com motores girando. MEGA_RECONECTA + GIRO_ANTES_MESA (sim OK, ponte × Mega falso OK). [?] no robô.
- OLHAR_PAREDES: WS09→WS10 SUCESSO 103 s, mas estratégia não atuou. Falta testar WS10→WS09.
- Noite: varredura da garra (tela :8092, só simulada); USB caiu 4x (hub -71).

## Sáb 28/11
- Varredura: mão deitada (inc ~0); calibração do lado pela câmera (plataforma_camera.sh). Falta ensaio físico.
- Sim provas BTT2/AMT/ATT1: robô saiu da arena 2x de ré pela boca do START 2. Corrigido: LIMITE_ARENA, SEM_RECUO_DESVIO (ré ali NUNCA), ASTAR_RETAS, DESVIO_RAPIDO, MEMORIA_TRECHO. BTT2 sem colisão, mas 150-245 s por trecho (limite 8 min). [SIM]
- Tarde (só nos arquivos, sem nota): painel (modo missão, slots, USB topo, câmera auto, pronto-início), camera.sh/calibrar_camera.sh, yamls de teste (reconhecer WS07/WS08, WS8→WS7 qualquer cubo) e das provas BTT2/ATT1.
- Na ATT1 das 18h53, a câmera reconheceu os cubos 26, 9 e 21. A missão usou o modo só navegação e terminou em 1.270 s, acima do limite de 1.200 s. As duas tentativas de FINISH falharam por LiDAR parado. [Saída da ATT1](fontes/logs/painel/missao_20261128_185348/saida.log)

## Logs brutos no disco (~/logs)
23/11: completo_*, garra_*; 25/11: fusion_*; 26/11: fusion_delta_*, garra_treino_*; 27/11: alcance_*, garra_treino_*; painel em logs/painel/. 

## Cronograma
- **Feito (real):** Fusion MESA2 + missão completa; WS05; WS09→WS10 (2x); encosto 9-10 cm.
- **Parcial:** AMCL (erra 15-35 cm, perde-se na volta); garra (pega isolada, sem slots, USB instável); desvio A* (correto, lento).
- **Falta:** testar no robô MEGA_RECONECTA, GIRO_ANTES_MESA, LOCALIZAR, OLHAR_PAREDES WS10→WS09, patches de 25-28/11; ensaio da varredura; slots na missão; ajuste_base na garra; resolver hub USB/alimentação; tempo do desvio.
