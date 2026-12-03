# Simulacao da arena manual - 28/11/2026 02:08

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| c01_meio_ws10 | OK | 179.7 s | WS10 | WS10 SUCESSO folga=10.4cm ang=-2.1 centro=-3.3cm | 179.7 s | 0.9 cm | 2.8 cm | 3.6 cm / 2.0 g | 26.0 cm |
| c02_encostada_oeste_ws10 | OK | 97.3 s | WS10 | WS10 SUCESSO folga=10.7cm ang=+0.5 centro=-1.5cm | 97.3 s | 6.6 cm | 21.6 cm | 2.4 cm / 0.7 g | 10.1 cm |
| c03_meio_ws03 | OK | 98.3 s | WS03 | WS03 SUCESSO folga=10.6cm ang=+0.7 centro=+3.3cm | 98.3 s | 6.8 cm | 12.0 cm | 4.0 cm / 0.6 g | 17.4 cm |
| c04_parcial_ws07 | OK | 273.5 s | WS07 | WS07 SUCESSO folga=10.9cm ang=+0.2 centro=+0.3cm | 101.8 s | 7.5 cm | 19.6 cm | 1.9 cm / 0.1 g | 22.8 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 171.7 s | 3.6 cm | 7.6 cm | 10.9 cm / 175.2 g | 30.7 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| c01_meio_ws10 | WS10 | 7.88 m | 1 |
| c02_encostada_oeste_ws10 | WS10 | 5.64 m | 1 |
| c03_meio_ws03 | WS03 | 4.47 m | 2 |
| c04_parcial_ws07 | WS07 | 5.53 m | 1 |
| c04_parcial_ws07 | FINISH | 6.68 m | 1 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| c01_meio_ws10 | 7 | 2 | 2 | 0 | 0 | 0 | 0 |
| c02_encostada_oeste_ws10 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| c03_meio_ws03 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| c04_parcial_ws07 | 7 | 2 | 2 | 0 | 0 | 0 | 0 |
