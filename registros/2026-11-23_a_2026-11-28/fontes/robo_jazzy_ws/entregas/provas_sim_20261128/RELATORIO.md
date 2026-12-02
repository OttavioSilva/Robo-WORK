# Navegação — melhorias que ficaram (sim BTT2/AMT/ATT I, 28/11/2026)

Tudo no `src` (roda sem build). Testado só na simulação (`~/sim_arena`), nada no robô.

| Marca | Arquivo | O que faz | Desligar / voltar |
|---|---|---|---|
| ASTAR_RETAS | `rota_retas.py` | Busca A* nos eixos quando os formatos prontos (até 4 retas) falham. Acha o desvio pelo leste com o corredor do meio bloqueado em < 1 s | `plano_retas(..., astar=False)` ou `.bak_astar_*` |
| LIMITE_ARENA | `alinhador_passagem.py` | Todo `_andar_reto` mantém o centro ≥ 0,25 m das paredes externas do mapa | `limite_arena_margem` |
| SEM_RECUO_DESVIO | `alinhador_passagem.py` | Remove o recuo de 25 cm do RETAS_DESVIO2 (levou o robô para fora da arena de ré). Sem rota → Nav2, sem ré | `.bak_sem_recuo_desvio_*` |
| DESVIO_RAPIDO | `retas_desvio.py`, `alinhador_passagem.py` | Pedaços de 1,2 m (eram 0,6); com objetos anda de frente (sem OLHAR_PAREDES); erro lateral ≤ 10 cm no meio fica para a próxima reta | `.bak_pedaco_*`, `.bak_desvio_rapido_*` |
| MEMORIA_TRECHO | `retas_desvio.py` | Lembra objetos a até 3 m durante o trecho (era 0,8 m: esquecia o bloqueio e ia e voltava) | `.bak_memoria3m_*` |

O desvio de obstáculos só age com `RETAS_DESVIO=1` (ou `ros2 param set /alinhador_passagem retas_desvio true`).

Resultado: com A*, o BTT2 chegou à WS07, WS01 e WS10 contornando o bloqueio total, sem colisão e sem sair da arena.
Ainda lento: 150–245 s por trecho (a prova tem 8 min para 10 trechos).
