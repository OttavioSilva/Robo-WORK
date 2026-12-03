# Simulacao da arena manual - 24/11/2026 11:35

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s01_oeste_sul | OK | 235.4 s | WS01 | WS01 SUCESSO folga=10.7cm ang=+0.2 centro=-1.5cm | 78.6 s | 9.5 cm | - | 2.6 cm / 0.2 g | 21.4 cm |
| | | | WS02 | WS02 SUCESSO folga=10.7cm ang=+0.7 centro=+0.8cm | 47.0 s | 5.1 cm | - | 2.6 cm / 0.5 g | 18.2 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 109.8 s | 1.0 cm | - | 10.7 cm / 3.3 g | 28.2 cm |
| s04_precision | PROBLEMA | 247.0 s | PP02 | PP02 SUCESSO folga=10.2cm ang=+0.4 centro=-1.6cm | 40.2 s | 9.0 cm | - | 2.3 cm / 0.3 g | 8.2 cm |
| | | | PP01 | PP01 SUCESSO folga=10.1cm ang=-0.2 centro=-0.2cm | 89.6 s | 7.0 cm | - | 2.1 cm / 0.3 g | 38.7 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 117.2 s | 0.0 cm | - | 10.7 cm / 4.2 g | 19.5 cm |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log |
|---|---|---|---|---|
| s01_oeste_sul | 21 | 4 | 10 | 0 |
| s04_precision | 16 | 4 | 2 | 0 |
