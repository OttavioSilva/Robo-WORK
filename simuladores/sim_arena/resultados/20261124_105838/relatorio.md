# Simulacao da arena manual - 24/11/2026 11:04

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| p1_rota_longa | OK | - s | MISSAO | executor terminou | 326.5 s | 2.0 cm | 37.3 cm | 15.4 cm / 0.0 g | 40.1 cm |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log |
|---|---|---|---|---|
| p1_rota_longa | - | - | - | - |
