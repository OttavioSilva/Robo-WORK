# Simulacao da arena manual - 28/11/2026 02:27

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| c01_meio_ws10 | PROBLEMA | - s | - | Nav2 nao ficou ativo (veja c01_meio_ws10_nav.log) | | | | | |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| c01_meio_ws10 | - | - | - | - | - | - | - |
