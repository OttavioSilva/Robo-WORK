# Simulacao da arena manual - 28/11/2026 00:31

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| fr_c1_ws07 | PROBLEMA | - s | - | Nav2 nao ficou ativo (veja fr_c1_ws07_nav.log) | | | | | |
| fr_c1_norte | OK | 74.9 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 74.9 s | 11.4 cm | - | 14.2 cm / 178.9 g | 33.1 cm |
| fr_c2_ws01 | OK | 61.5 s | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 61.5 s | 1.8 cm | - | 12.7 cm / 174.3 g | 39.6 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| fr_c1_norte | FINISH | 6.88 m | 0 |
| fr_c2_ws01 | FINISH | 2.84 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| fr_c1_ws07 | - | - | - | - | - | - | - |
| fr_c1_norte | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| fr_c2_ws01 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
