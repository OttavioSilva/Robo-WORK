# Mapa manual na arena — 24/11/2026

Estado final do dia: robô roda com o **mapa desenhado à mão + AMCL** (`~/subir_robo.sh --manual`).
O SLAM do zero foi abandonado: entortou duas vezes, e na primeira o Mega caiu do USB às 13:35 e o mapa se perdeu.

## Como subir
```
~/subir_robo.sh --manual        # ponte, LiDAR, odom, map_server (arena_contorno) + AMCL + vigia + bloqueios, Nav2
```
Robô na caixa 1 (START de cima), virado para a arena. Trocar de caixa: `python3 ~/robo_jazzy_ws/ferramentas/subida_unica/escolher_caixa.py arena_manual/arena_manual 2`.

## Arquivos de dados (em `~/mapas/arena_manual/`, cópia em `arena_manual_copia/`)
| Arquivo | O quê |
|---|---|
| `arena.pgm/.yaml` | desenho original (mesas maciças) — não muda |
| `arena_contorno.pgm/.yaml` | **em uso**: mesas e paredes grossas só com borda de 10 cm (`gerar_contorno.py`) |
| `arena_manual_pontos.yaml` | START/FINISH caixa 1 = **(0,882; 5,326; 0,7°)** medido pelo LiDAR com o robô na caixa (o 0,30 do desenho estava 58 cm atrás); START_2/FINISH_2 caixa 2 = (0,30; 4,137) **ainda pelo desenho, não medido** |
| `arena_manual_service_areas.yaml` | 16 mesas pelas medidas reais (mesas confirmadas no lugar pelo usuário) |
| `marcadores_start.py` | mostra START/FINISH no RViz (`/station_manager/markers`) |

## Patches (todos em `ferramentas/patches/`, com marca, backup e `--desfazer`; cópias aqui)
| Patch | Arquivo | O quê | Testado |
|---|---|---|---|
| START_FORCADO | vigia_localizacao.py | antes da 1ª pose boa e parado no START: força o AMCL no START; nunca busca global antes de localizar bem (param `start_forcado`) | nó real, domínio 77; no robô forçou o START corretamente |
| CORRIGE_POSE_MESA | alinhador_passagem.py | após encosto com SUCESSO, recoloca o AMCL pela face cadastrada + medição do LiDAR (2–40 cm, 1–15°; param `corrige_pose_mesa`) | `test/test_corrige_pose_mesa.py`; **no robô: WS08 corrigiu 23,2 cm, WS07 28,0 cm/8,6°** |
| MESA_CONTORNO | ~/subir_robo.sh | `--manual` usa `arena_contorno.yaml` | map_server isolado; no robô: deslocar 10 cm para dentro da mesa derruba o encaixe de 60% para 14% (mapa maciço: 62%) |
| TELEOP_CAIXA2 | teleop_mapeamento_joy.py | D-pad esq/dir 2× = START_2/FINISH_2 | cópia |
| TELEOP_RAPIDO | teleop_mapeamento_joy.py | 0,15/0,12/0,35 (teto do suavizador 0,20/0,16/0,40) | cópia |
| SALVAR_PONTOS | subida_unica/salvar_mapa.sh | grava os pontos marcados (antes 0,0,0 fixo) | arquivos falsos |
| SLAM_RAPIDO | slam_mapping.yaml | occupancy 0,18, map_update 1,0 (só SLAM; hoje sem uso) | cópia |

Ferramenta nova: `ferramentas/subida_unica/escolher_caixa.py`.

## Resultados no robô (bags em `~/bags/`)
- `encosto_ws08_corrige_pose_*`: WS08 SUCESSO (folga 9,9 cm, −2,7°) e WS07 SUCESSO na 2ª (10,0 cm, −1,7°). 1ª ida à WS07 falhou: AMCL saltou ~37 cm no caminho (ainda com mapa maciço).
- `ws10_mesa_contorno_*`: primeiro teste com o mapa de contorno (goals do RViz perto da SH03, depois SH01).

## Pendências conhecidas
1. **Vigia com o contorno**: na pose certa o encaixe fica ~62% (gente/caixas) e o limite "ok" é 70% → fica em "dúvida". Recalibrar parado em vários pontos.
2. **Passagem de 0,35 m perto da SH03** detectada pelo alinhador com o mapa de contorno — conferir se é efeito do contorno.
3. **Caixa 2**: medir o START_2 com o robô na caixa.
4. **START_FORCADO** sobrescreve o "2D Pose Estimate" do RViz por até o robô andar: deve parar ao receber /initialpose externo.
5. `bloqueios_rota.py` não sobe no `subir_tudo.sh` (só no `--manual`).
6. Envio de missão: `/ir_para_area` perde a mensagem se publicada antes de o alinhador estar ligado (a WS10 se perdeu 2×).

## Desfazer tudo (ordem inversa)
```
cd ~/robo_jazzy_ws/ferramentas/patches
python3 aplicar_mesa_contorno.py --desfazer
python3 aplicar_corrige_pose_mesa.py --desfazer
python3 aplicar_start_forcado.py --desfazer
```
