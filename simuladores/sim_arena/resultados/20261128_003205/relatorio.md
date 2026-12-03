# Simulacao da arena manual - 28/11/2026 00:36

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| fr_c1_ws07 | OK | 29.2 s | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 29.2 s | 12.5 cm | - | 16.3 cm / 179.9 g | 15.0 cm |
| fr_c1_norte | OK | 87.2 s | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 87.2 s | 16.3 cm | - | 9.6 cm / 179.1 g | 29.1 cm |
| fr_c2_ws01 | OK | 58.5 s | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 58.5 s | 2.0 cm | - | 4.9 cm / 177.5 g | 18.8 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| fr_c1_ws07 | FINISH | 1.7 m | 0 |
| fr_c1_norte | FINISH | 6.85 m | 0 |
| fr_c2_ws01 | FINISH | 2.59 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| fr_c1_ws07 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| fr_c1_norte | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| fr_c2_ws01 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
