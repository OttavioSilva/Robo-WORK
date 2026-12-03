# Alinhador/destravar — melhorias a partir do bag arena_start (13/11/2026)

Bag: `~/bags/arena_start_20261113_112926_056396` (11:29:33–11:49:29, 9 goals, Nav2 reiniciado 11:35).
Somente leitura do bag; nenhum goal, movimento ou restart feito por esta sessão. Stack do robô estava ligada
(ROS_DOMAIN_ID 0): testes ROS e sondas Nav2 **não** foram rodados.

Estados (skill robo-work-nav-melhoria): **implementado** e **testado offline** = sim. **Ativo no robô** = não
(o alinhador/destravar rodando carregaram o código antigo; vale na próxima subida). **Testado fisicamente** = não.

## 1. Causas identificadas (medidas no bag)

| # | Causa | Evidência |
|---|---|---|
| H | IMU caindo e Mega resetando (hardware) | 116× "BNO055 not detected", 113,6 s sem `/imu/data` (maiores: 25,8 s 11:40:16; 17,7 s 11:48:03), 4 resets do Mega 11:37:20 com `Serial write failed: Input/output error`; alinhador parado 24 s + 8 s + 17 s por "IMU parado" (proteção correta) — `analise_bag/saude.txt` |
| A | Destravar não tem giro de ORIENTAÇÃO: só a varredura do smart_spin (máx 40°, para na 1ª abertura frontal) | 11:41:26 e 11:41:53: "giro +40 para o caminho (+162/+157)" → smart_spin parou com 6,9°/7,3° (IMU +9/+10); depois "retomar: caminho para trás: o DWB não dá ré" → falhar |
| B | Pulso de correção de rumo da saída lateral não gira | 11:45:35–11:45:42: `wz −0,020` por ~0,3 s, yaw IMU −108,4 → −107,4 → −108,4 (ruído). Pulso = erro/0,26 − 0,06 com `w_real` 0,26 rad/s (26/10, PWM 80); hoje `minimum_rotation_pwm` 50 (~0,15 rad/s). Laço "Rumo saiu −5° / Paredes acabaram" 23 s (11:38:52) e 37 s (11:45:35) — `analise_bag/pulso_giro_11h45.txt` |
| C | Espera "SEM CAMINHO 2×2 s" repetida no mesmo lugar | 3 chamadas (11:41:19, 11:41:34, 11:43:44), ~6 s cada, sem caminho depois |
| D | TRAJETO CURTO repete tentativa sem progresso | 11:46:56–11:47:13: 2 tentativas "andei 0 cm" antes de "fiquei a 31 cm: sigo pelo Nav2" |
| E | Obstáculo real / destino colado em obstáculo | 31 falhas do planner, 66,6 s sem caminho; 14 sem caminho nem com /map+scan; custo do destino 58; ROTA_MAPA_OBSTACULO 44 células a < 35 cm (1,57; 2,34) — `analise_bag/relatorio.txt`, `fig_falha_114114.png` |
| F | IsPathValid com yaw 0 nas poses do NavFn | 128 FAILURE, 121 sem letal/inscrito no centro (footprint assimétrico testado na orientação errada) |
| G | SLAM em mapping | correções até 18,1 cm / 22,6° (11:48:32, logo depois de buraco da IMU) |

O deslize lateral em si funcionou (ICP 29 de 40 cm pedidos, dx −2; saídas laterais SUCESSO).

## 2. Melhorias implementadas (cada uma com marca, parâmetro e `--desfazer`)

| Patch | Arquivo(s) | Padrão | O que faz |
|---|---|---|---|
| `ORIENTAR_CAMINHO` | `recuperacao_avancada.py`, `destravar_node.py` | **LIGADO** (`giro_orientar` true) — é a única diferença para a baseline no próximo teste | Novo giro de orientação no destravar, separado da varredura. Só com caminho **atual** do planner e caminho a ≥ 45°. Antes: área varrida inteira livre pelo LiDAR (margem 4,5 cm, ≥ 50% observada) e polígono `stopped` do CM livre; lado curto primeiro, o outro lado só se o curto estiver barrado (acumulado ≤ `giro_orientar_max_graus` 360; nunca 360 inteiro). Durante: o próprio destravar gira a 0,15–0,20 rad/s (limitado no parâmetro; nunca acima do DWB), reavalia os próximos 30° a cada scan, para no CM, cancelamento, comando estrangeiro/controlador, sensor parado ou IMU sem progresso 2 s. Verificação pelo yaw da IMU acumulado (sobra ≤ 20°). Falhou → não repete no lugar (Histórico); goal novo libera. Lateral/mover/retomar continuam antes; varredura de 40° continua como alternativa. |
| `SEM_CAMINHO_UNICO` | idem | desligado (`sem_caminho_unico`) | Na 2ª chamada no mesmo lugar (15 cm, 120 s) não repete a espera de 2×2 s. |
| `PULSO_GIRO_ADAPTA` | `alinhador_passagem.py` (`TravessiaLateral`) | desligado (`pulso_giro_adapta`) | Pulso de giro que girou < 35% do pedido (IMU medida depois do assentar) → próximo 1,6× mais longo (até 3×, máx 1,2 s). Mesmo `wz`; só o tempo. 5 pulsos fracos seguidos → para as correções finas (> 7° a segurança continua). Deslize não tocado. |
| `CURTO_SEM_PROGRESSO` | `alinhador_passagem.py` (`_trajeto_curto`) | desligado (`curto_sem_progresso`) | Da 2ª tentativa em diante, se não aproximou 2 cm, para de repetir (segue para o Nav2 como antes). |

**Não implementado (e por quê):**
- `VIRAR_SEM_PLANNER` (pré-giro do alinhador pela rota do mapa quando o planner falha): proibido pela skill do projeto ("Não realizar pré-giro baseado em rota estática não validada"). Pelo mesmo motivo o ORIENTAR exige caminho atual do planner.
- IsPathValid/yaw do NavFn (F): é do Nav2 (executor); mudar exige perfil isolado e A/B. Registrado.
- IMU/Mega (H): hardware — software não corrige. Alimentação/I2C do BNO055.
- Rotas longas autônomas do alinhador sem Nav2, contorno por caixa com novas rotas próprias, árvore de decisão nova: **não** feitos nesta rodada (escopo grande; exigiria componente novo e violaria "uma mudança por teste").

## 3. Testes

- Novo: `src/robo_navigation/test/test_alinhador_autonomo_20261113.py` — **47 aprovados / 0 falhas**, sem ROS
  (28 de comportamento + 19 de convivência: o `--desfazer` de cada patch anterior continua igual).
  Cenários da lista do usuário cobertos: 1 rota longa/orientação 165°; 2 giros 90/180/360/−90/−180 (IMU acumulada);
  3 giro interrompido por caixa que aparece; 4/5 caixa com saída pela esquerda/direita (contorno lateral preferido);
  6 sem passagem segura (para sem girar); 8 giro seguido de retomada; 9 sem progresso (motor travado) não repete;
  10 bloqueio repetido sem nova espera; 11 cancelamento no giro; 12 goal novo libera; 15 regressão lateral
  (comandos idênticos ao código anterior com o parâmetro desligado e com motor bom); 16 exclusividade (comando
  estrangeiro para na hora; sem exclusividade nenhuma manobra); lado longo e limite; sem caminho atual não orienta;
  velocidade ≤ 0,20; patches aplicam/recusam/desfazem em qualquer ordem e reproduzem o src atual.
- Não cobertos offline: 7 (lateral + replanejamento: só o lado do destravar), 13 (passagem estreita/T, só regressão
  pela suíte), 14 (bancada, só regressão pela suíte) — dependem do Nav2/robô.
- Suíte pura (sem 3 testes ROS e 2 de sondas Nav2, `ROS_DOMAIN_ID` 187, descoberta OFF): **444 aprovados / 0 falhas**
  (`pytest_suite.log`). A 1ª rodada deu 424/1: a 1ª versão do ORIENTAR reescrevia a linha do RE_LONGA e quebrava o
  `aplicar_re_longa.py --desfazer`; corrigido com âncoras próprias no `destravar_node.py` e teste de convivência.
  Não rodados (robô ligado no domínio 0): `test_controlador_orfao_ros`, `test_destravar_ros_isolado`,
  `test_substituicao_goal_ros`, `test_config_integrada`, `test_giro_travado` — rodar com a stack desligada.
- Replay de decisões com o bag (`scripts/replay_decisoes.py`, saída `analise_bag/replay_decisoes.txt`): código antigo
  reproduz 7/8 decisões do log (a 8ª difere pelo histórico, que o replay não reconstrói); o novo muda **uma**:
  11:41:52 `giro +40` → `orientar +157` (área livre, 64% observada). 11:41:26 não orienta (planner sem caminho);
  11:42:34 recusa (11 pontos do LiDAR na área varrida) — igual a antes.
- Mini-sim da saída lateral (modelo, não medida completa: atraso de partida 0,35 s, 9°/s, deriva 2°/s): antigo aborta
  em 47,6 s ("rumo saindo demais"), novo com o parâmetro termina com rumo −4,4°.

## 4. Habilitado × bloqueado

- Habilitado no código (próxima subida): ORIENTAR_CAMINHO.
- Pronto mas desligado (ligar 1 por teste): SEM_CAMINHO_UNICO, PULSO_GIRO_ADAPTA, CURTO_SEM_PROGRESSO.
- Inalterado: ré do destravar (RE_LIBERADA de 12/11 continua true), CM, footprint, DWB, árvore, SLAM, GANHO_LATERAL.

## 5. Precisa de validação física

- ORIENTAR: o giro real a 0,15–0,20 rad/s com o robô pesado e frisos; overshoot no fim (o código corta a 3°); CM
  (`giro_esq/giro_dir`) parando no meio; IMU caindo durante o giro (para em 2 s sem progresso — correto, mas pode
  frustrar o giro enquanto o hardware falhar).
- PULSO_GIRO_ADAPTA: se 0,5–1,2 s de pulso de fato giram sem overshoot; efeito na deriva da saída lateral.
- Hardware H antes de qualquer conclusão: com a IMU caindo, giros e alinhador param por proteção.

## 6. Ativação e rollback

Ativar (próxima subida normal, sem nada a mais): `~/subir_robo.sh` (ORIENTAR já vem ligado).
Em tempo de execução:
```
ros2 param set /destravar giro_orientar false            # volta ao giro de 40 graus (como antes)
ros2 param set /destravar sem_caminho_unico true         # teste seguinte
ros2 param set /alinhador_passagem pulso_giro_adapta true
ros2 param set /alinhador_passagem curto_sem_progresso true
```
Rollback do código (qualquer ordem; os nós precisam reiniciar para valer):
```
cd ~/robo_jazzy_ws
python3 ferramentas/patches/aplicar_curto_sem_progresso.py --desfazer
python3 ferramentas/patches/aplicar_pulso_giro_adapta.py --desfazer
python3 ferramentas/patches/aplicar_sem_caminho_unico.py --desfazer
python3 ferramentas/patches/aplicar_orientar_caminho.py --desfazer
```
Rollback total por cópia: `cp entregas/alinhador_autonomo_20261113/backup_antes/*.py src/robo_navigation/scripts/`
(SHA256 em `backup_antes/SHA256SUMS`).

## Arquivos
`backup_antes/` (3 arquivos + SHA256), `diff_*.patch`, `scripts/` (saude_bag, janela_giro, replay_decisoes,
sim_lateral), `analise_bag/` (relatório do analisador, linha do tempo, planner, saúde, replay, pulso 11:45, figura).
Patches: `ferramentas/patches/aplicar_{orientar_caminho,sem_caminho_unico,pulso_giro_adapta,curto_sem_progresso}.py`
e `_patch_multi.py`.

---

# Rodada 2 — teste físico 13/11 13:14–13:20 (SEM bag; logs dos nós em `teste_1314_sem_bag/`)

Primeiro teste com ORIENTAR_CAMINHO ligado. O gravador não foi aberto: as conclusões vêm dos logs do alinhador,
destravar, controller_server e bt_navigator (horários do nó).

## Causas
| Hora | O que o log mostra | Causa |
|---|---|---|
| 13:17:04 | goal (2,06; 1,94) atrás do robô em (2,13; 4,92): "Planner: sem caminho; sigo a rota do mapa" → GOAL FINAL direto no Nav2, **sem pré-giro** | O VIRAR_CAMINHO do alinhador só gira com caminho do planner. O Nav2 legado (DWB sem ré, sem giro no lugar) não vira 180°: oscilou e chamou o destravar. |
| 13:17:21 | destravar (planner sem caminho): varredura smart_spin +7,9° | Correto pela regra (sem caminho atual não orienta). |
| 13:17:33 | destravar (planner ok): **orientar +164** escolhido → "LiDAR: 1 ponto na área varrida no arco seguinte", girou 6° → ré nao_verificado → FALHA | Checagem em movimento rígida demais (1 ponto num scan tirado girando), apesar da foto parada dar a área livre. |
| 13:18:25 | rota curta: VIRAR_CAMINHO do alinhador girou +157° e deu SUCESSO | O giro grande funciona quando é o **alinhador** que gira, antes do Nav2. |
| 13:18:34–13:19:02 | Nav2 até (2,19; 3,78); robô parou em (2,10; 3,76), **9 cm do goal** (tol. 6 cm); controller "No valid trajectories out of 400" → "Controller patience exceeded"; destravar com caminho de 3 pontos (sem direção) → "sem alternativa segura" | Preso NO goal, perto de obstáculo: ninguém fazia os últimos cm. |

**Relação Nav2 × ação correta:** no perfil legado o Nav2 só anda para a frente ao longo do caminho. O giro grande deve
ser do alinhador, antes de entregar o goal (como na rota curta); o destravar é a reserva; e a chegada fina perto de
obstáculo, quando o DWB não acha trajetória, também deve ser do alinhador (manobras guardadas pelo LiDAR).

## Correções (rodada 2)
| Patch | Padrão | O que faz |
|---|---|---|
| `ORIENTAR_CAMINHO` **v2** (ORIENTAR_ROBUSTO) | ligado, `giro_orientar_reavaliar` 3 | Durante o giro, se a checagem em movimento acusar algo: para, foto PARADA, reavalia o arco que falta com o critério do início (margem 4,5 cm, ≥ 50% observado). Livre → continua (até 3×); barrado → para. CM continua parando na hora. `0` = v1. |
| `VIRAR_REPLANEJA` | ligado (`virar_replaneja`) | VIRAR_CAMINHO sem caminho do planner: limpa costmaps, 1,5 s, replaneja; ainda sem caminho → rota do mapa **só** se o 1º metro estiver livre no costmap de obstáculos atual (validação por sensor; sem costmap não vira). Giro pelo `_girar_seguro` de sempre. |
| `CHEGADA_PERTO` | ligado (`chegada_perto`, raio 0,15 m) | Nav2 falhou (não cancelado) a ≤ 15 cm do goal → alinhador termina com `_deslocar_ate` (LiDAR) e `_girar_seguro` para o ângulo do goal; SUCESSO só com ≤ 10 cm e ≤ 10°. |

Cada um escreve a própria marca no log (`ORIENTAR_ROBUSTO n`, `VIRAR_REPLANEJA:`, `(CHEGADA_PERTO)`), então dá para
separar no mesmo bag. Continuam desligados: `sem_caminho_unico`, `pulso_giro_adapta`, `curto_sem_progresso`.

Lição de processo: o teste de convivência pegou de novo um patch novo quebrando o `--desfazer` de um anterior
(VIRAR_REPLANEJA usava a linha do PRE_GIRO_UNICO como âncora); corrigido com âncora própria (`planner_id`).

## Testes (rodada 2)
- `test_alinhador_autonomo_20261113.py`: **60 aprovados / 0 falhas** (ponto fantasma: v1 aborta, v2 reavalia parado e
  completa 164°; caixa real continua parando; VIRAR_REPLANEJA: replanejar resolve / rota do mapa validada / objeto no
  1º metro não vira / sem costmap não vira / desligado = antes; CHEGADA_PERTO: 9 cm do teste termina / preserva
  ângulo / longe não mexe / bloqueado falha; 6 patches aplicam/recusam/desfazem; convivência com todos os anteriores).
- Suíte pura (sem 3 testes ROS e 2 de sondas; robô ligado): ver `pytest_suite_v2.log` — **457 aprovados / 0 falhas**.

## Ativação / rollback (rodada 2)
Ativa na próxima subida do Nav2 (o alinhador e o destravar rodam do src). Em execução:
```
ros2 param set /destravar giro_orientar_reavaliar 0          # v1 do ORIENTAR
ros2 param set /alinhador_passagem virar_replaneja false
ros2 param set /alinhador_passagem chegada_perto false
```
Código: `python3 ferramentas/patches/aplicar_{chegada_perto,virar_replaneja}.py --desfazer` (independentes);
o ORIENTAR v2 sai com `aplicar_orientar_caminho.py --desfazer` (tira v1 e v2 juntos).
