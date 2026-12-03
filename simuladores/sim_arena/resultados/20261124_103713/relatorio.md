# Simulacao da arena manual - 24/11/2026 10:57

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| p1_rota_longa | PROBLEMA | - s | MISSAO | executor terminou | 732.4 s | 0.0 cm | 35.9 cm | 29.7 cm / 0.0 g | 42.9 cm |
| p2_mesa_inacessivel | OK | - s | MISSAO | executor terminou | 444.3 s | 3.3 cm | 94.8 cm | 9.5 cm / 0.0 g | 206.2 cm |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log |
|---|---|---|---|---|
| p1_rota_longa | - | - | - | - |
| p2_mesa_inacessivel | - | - | - | - |
