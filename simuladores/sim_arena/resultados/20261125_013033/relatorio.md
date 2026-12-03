# Simulacao da arena manual - 25/11/2026 01:36

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s07_obst_corredor_oeste | PROBLEMA | 344.5 s | WS02 | WS02 SUCESSO folga=10.5cm ang=-0.1 centro=+1.2cm | 89.7 s | 0.5 cm | 4.9 cm | 2.0 cm / 0.2 g | 42.9 cm |
| | | | WS01 | WS01 SUCESSO folga=10.8cm ang=+0.9 centro=+0.1cm | 61.7 s | 3.2 cm | 6.2 cm | 2.7 cm / 0.8 g | 17.5 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 193.1 s | 0.0 cm | 8.1 cm | 542.3 cm / 16.1 g | 532.8 cm |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log |
|---|---|---|---|---|
| s07_obst_corredor_oeste | 33 | 4 | 2 | 2 |
