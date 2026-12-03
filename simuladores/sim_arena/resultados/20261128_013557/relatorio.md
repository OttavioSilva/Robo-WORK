# Simulacao da arena manual - 28/11/2026 01:54

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| c01_meio_ws10 | PROBLEMA | 211.4 s | WS10 | WS10 SUCESSO folga=10.0cm ang=-2.3 centro=-3.1cm | 211.4 s | 0.0 cm | 4.1 cm | 2.8 cm / 2.3 g | 45.8 cm |
| c02_encostada_oeste_ws10 | OK | 73.9 s | WS10 | WS10 SUCESSO folga=10.0cm ang=+0.7 centro=-3.3cm | 73.9 s | 6.0 cm | 23.2 cm | 2.4 cm / 0.9 g | 11.1 cm |
| c03_meio_ws03 | OK | 86.6 s | WS03 | WS03 SUCESSO folga=10.4cm ang=+0.8 centro=+1.1cm | 86.6 s | 0.7 cm | 9.1 cm | 5.5 cm / 0.5 g | 43.7 cm |
| c04_parcial_ws07 | OK | 217.0 s | WS07 | WS07 SUCESSO folga=8.4cm ang=+0.2 centro=nd | 82.3 s | 7.3 cm | 19.3 cm | 0.7 cm / 0.2 g | 22.3 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 134.6 s | 4.5 cm | 20.8 cm | 14.5 cm / 178.6 g | 47.5 cm |
| c05_duas_alternadas | PROBLEMA | 373.5 s | WS10 | WS10 SUCESSO folga=10.5cm ang=+0.2 centro=-0.4cm | 127.6 s | 0.0 cm | 5.3 cm | 2.3 cm / 0.3 g | 35.1 cm |
| | | | FINISH | SEM RESPOSTA (timeout 240 s) | 245.9 s | 3.9 cm | 2.6 cm | 175.8 cm / 21.2 g | 26.9 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| c01_meio_ws10 | WS10 | 7.49 m | 1 |
| c02_encostada_oeste_ws10 | WS10 | 5.54 m | 1 |
| c03_meio_ws03 | WS03 | 4.39 m | 1 |
| c04_parcial_ws07 | WS07 | 5.39 m | 1 |
| c04_parcial_ws07 | FINISH | 6.83 m | 1 |
| c05_duas_alternadas | WS10 | 6.83 m | 1 |
| c05_duas_alternadas | FINISH | 8.48 m | 3 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| c01_meio_ws10 | 14 | 2 | 2 | 1 | 0 | 1 | 1 |
| c02_encostada_oeste_ws10 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| c03_meio_ws03 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| c04_parcial_ws07 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| c05_duas_alternadas | 35 | 6 | 2 | 2 | 6 | 2 | 2 |
