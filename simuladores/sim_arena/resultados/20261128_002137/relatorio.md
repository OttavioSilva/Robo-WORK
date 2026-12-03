# Simulacao da arena manual - 28/11/2026 00:25

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| fr_c1_ws07 | OK | 29.5 s | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 29.5 s | 11.0 cm | - | 12.9 cm / 176.4 g | 12.9 cm |
| fr_c1_norte | OK | 87.0 s | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 87.0 s | 13.8 cm | - | 11.0 cm / 179.4 g | 33.0 cm |
| fr_c2_ws01 | OK | 54.5 s | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 54.5 s | 2.6 cm | - | 7.7 cm / 174.1 g | 23.4 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| fr_c1_ws07 | FINISH | 1.75 m | 0 |
| fr_c1_norte | FINISH | 6.99 m | 0 |
| fr_c2_ws01 | FINISH | 2.46 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| fr_c1_ws07 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| fr_c1_norte | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| fr_c2_ws01 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
