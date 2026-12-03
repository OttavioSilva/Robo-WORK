# Sessão 25–26/11/2026 — garra: ALVO_IDS, painel web, slots e pegada pela câmera

## Commits (repo garra, branch `feat/calibrar-slots`, sem push)
| commit | o quê |
|---|---|
| `5ec3421` | 3 slots calibrados (plataforma Y −0,100 / −0,004 / 0,092), ponto `entrega`, `GARRA_CAM_RES`, `.gitignore` |
| `5c42a8e` | **ALVO_IDS**: `alcance_cubo` lê os IDs de `/coleta/pedido`, repassa em `/coleta/alvo_ids`; `camera_cubo` só mira nos pedidos e publica `/cubo_alvo_id`; coleta responde `ok <id>`. Teste `test/test_alvo_ids.py` |
| `e1406f6` … | **PAINEL_GARRA** `scripts/painel_garra_web.py` + `scripts/teste_slots_mesas.py` |
| `cb066c1` | chave "checar colisão": desligada vai direto ao `joint_trajectory_controller` |
| … | monitor em nó separado, poses sem plataforma, plataforma tenta 3×, passo `pegar ID`, edição de poses |

## Painel web (`scripts/painel_garra_web.py`, porta 8091, só localhost)
- Abrir de outro PC: VS Code → aba PORTS → Forward 8091, ou `ssh -L 8091:localhost:8091 marcos@<robo>`.
- Eixos J1–J3, pinça J4 (60 aberta / 90 fechada), plataforma Y; limites mín/máx gravados por eixo.
- Poses com nome (juntas + pinça + plataforma opcional). Só poses com `slot` usam a plataforma (câmera).
- Sequências (uma ação por linha): `pose`, `juntas`, `pinca abrir|fechar|G`, `plat Y`, `esperar S`, `seq NOME`, `pegar ID`.
- ROS: nome em `/garra/sequencia` → `/garra/sequencia/resultado` (`ok NOME` / `falhou NOME: motivo`).
- Tudo em `garra_coleta/config/painel_garra.yaml` (backup `.bak_painel_<data>` a cada gravação).
- Checagem de colisão DESLIGADA: o modelo do MoveIt acusa colisão `P_1`/`Base`… × `robo_base` em poses reais (slot). Corrigir o modelo antes de religar.

## Poses gravadas pelo usuário (medidas na garra real)
- `pronta` 20,1 / −36,1 / 60,2
- `slot_0` −9,5 / 101,5 / −44,0, plat 0,091 (**pose boa de pegar/deixar no slot**)
- `slot_1`, `slot_2` ainda com a pose antiga 1,1 / 101,5 / −49,8 (plat −0,004 e 0,092) → regravar com a pose do `slot_0`. Atenção: `slot_0` e `slot_2` estão com a plataforma no mesmo lugar.
- `acima_mesa_5/10/15` = posição EXATA de soltar em cada mesa (sem plataforma).
- Poses calculadas pelo modelo (`acima_slot`, `mesa_N`) foram apagadas a pedido do usuário.

## Sequências
- `guardar_slot_N`: pronta → slot_N → abre → pronta
- `tirar_slot_N`: pronta → abre → slot_N → fecha → pronta
- `entregar_mesa_5/10/15`: pronta → acima_mesa_N → abre → pronta
- `simular_slot0_mesa5`, `so_pegar_cubo2`, `treino_cubo2`, `missao_cubo2_slot2` (pegar 2 → slot 2 → pronta → tirar slot 2 → mesa 5)

## Resultado do teste da câmera (01:45–01:52)
- Cubo 2 a 26 cm do para-choque (x 0,538): fora do alcance; base não anda (`ajuste_base` desligado de propósito) → coleta não fecha.
- Cubo aproximado (x 0,476, y −0,062): plataforma alinhou em −0,067, `pegar_cubo` desceu, pegou e voltou para pronta → **`Coleta: ok 2`**. Pegada pela câmera funciona.
- Mas a missão já tinha sido cancelada no painel; o `alcance_cubo` continuou com o pedido ativo e pegou sozinho. **Pendente:** ao PARAR, o painel deve cancelar a coleta (o `alcance_cubo` precisa de um comando de cancelar).
- Janela de pegada: x 0,415–0,49 (14–21,5 cm do para-choque, ideal 17), plataforma −0,10 a 0,09.

## Como subir (domínio 42, isolado da navegação no domínio 0)
Logs/env em `~/logs/garra_teste_20261126_001234/` (`env.sh`: `ROS_DOMAIN_ID=42`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `GARRA_PORTA=…usb-0:3.3…`).
```
source ~/logs/garra_teste_20261126_001234/env.sh
ros2 launch garra_moveit_config garra_real.launch.py use_rviz:=false
ros2 launch garra_coleta camera_cubo.launch.py apoio:=0.05      # altura da mesa do cubo
ros2 run garra_coleta plataforma_y
ros2 launch garra_coleta pegar_cubo.launch.py
ros2 run garra_coleta alcance_cubo --plataforma --validade-cubo 3
cd ~/robo_work_teste/garra && python3 scripts/painel_garra_web.py
```
Sem `ajuste_base` (publicaria em `/cmd_vel_nav`).

## Problemas de hardware vistos
- 00:44:38: hub USB caiu — Mega da garra, Mega da base e webcam desconectaram juntos (voltaram ~00:52). Driver da garra e câmera tiveram de ser reiniciados; a ponte da base reconectou. Suspeita: hub/alimentação (pico dos servos). Testar webcam fora do hub dos Megas.
- Webcam caiu sozinha uma vez (~4 min após subir).
- Sem câmera a plataforma não anda ("camera nao ve o tag").

## Pendente
1. PARAR do painel cancelar a coleta no `alcance_cubo`.
2. Regravar `slot_1`/`slot_2` com a pose do `slot_0` e plataformas distintas.
3. Rodar `missao_cubo2_slot2` inteira com o cubo a ~17 cm.
4. Executor: `CAPACIDADE_SLOTS = 4` → 3 (o usuário disse que fez o patch, mas o arquivo ainda tinha 4 em 25/11).
5. Integrar slots no executor (hoje `/entregar_cubo` entrega o cubo dos dedos, não de um slot). As sequências do painel (`/garra/sequencia`) são o caminho.
6. Corrigir o modelo de colisão do MoveIt.
7. Regra BMT: 6 min (votado), 4 cubos na mesa, 3 a manipular, máx. 3 no robô.
