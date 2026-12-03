# Simulacao da arena manual - 27/11/2026 03:05

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r03 | OK | 1063.9 s | WS01 | WS01 SUCESSO folga=8.8cm ang=+1.2 centro=+1.5cm | 70.3 s | 7.1 cm | - | 1.5 cm / 1.2 g | 15.4 cm |
| | | | WS09 | WS09 SUCESSO folga=10.2cm ang=+1.0 centro=+0.4cm | 131.7 s | 4.5 cm | - | 1.8 cm / 0.8 g | 21.2 cm |
| | | | WS10 | WS10 SUCESSO folga=10.7cm ang=+0.7 centro=-2.2cm | 119.0 s | 4.5 cm | - | 2.9 cm / 0.8 g | 20.9 cm |
| | | | WS09 | WS09 SUCESSO folga=10.3cm ang=+0.8 centro=+3.0cm | 107.6 s | 8.7 cm | - | 2.3 cm / 0.6 g | 23.5 cm |
| | | | WS05 | WS05 SUCESSO folga=10.7cm ang=+0.9 centro=+1.7cm | 117.8 s | 4.5 cm | - | 4.2 cm / 1.0 g | 17.2 cm |
| | | | WS09 | WS09 SUCESSO folga=10.6cm ang=+0.4 centro=+0.2cm | 84.3 s | 4.2 cm | - | 2.4 cm / 0.2 g | 19.7 cm |
| | | | WS01 | WS01 SUCESSO folga=10.6cm ang=-1.8 centro=-0.4cm | 157.9 s | 5.3 cm | - | 1.6 cm / 1.9 g | 74.6 cm |
| | | | WS10 | WS10 SUCESSO folga=10.3cm ang=-0.3 centro=-3.3cm | 97.9 s | 2.3 cm | - | 3.0 cm / 0.2 g | 14.6 cm |
| | | | WS01 | WS01 SUCESSO folga=9.8cm ang=+0.8 centro=+1.2cm | 101.4 s | 8.4 cm | - | 1.2 cm / 0.6 g | 15.2 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 76.1 s | 1.7 cm | - | 5.8 cm / 179.8 g | 17.8 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r03 | WS01 | 5.34 m | 0 |
| r03 | WS09 | 10.71 m | 0 |
| r03 | WS10 | 5.59 m | 0 |
| r03 | WS09 | 5.5 m | 0 |
| r03 | WS05 | 5.32 m | 0 |
| r03 | WS09 | 5.95 m | 0 |
| r03 | WS01 | 8.54 m | 0 |
| r03 | WS10 | 6.51 m | 0 |
| r03 | WS01 | 6.32 m | 0 |
| r03 | FINISH | 5.18 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r03 | 7 | 2 | 2 | 0 | 0 | 0 | 0 |
