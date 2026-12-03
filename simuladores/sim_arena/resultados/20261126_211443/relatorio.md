# Simulacao da arena manual - 26/11/2026 21:28

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| t01_ilha_norte | PROBLEMA | 797.3 s | WS10 | WS10 SUCESSO folga=10.6cm ang=+0.5 centro=-1.9cm | 85.2 s | 7.8 cm | - | 2.3 cm / 0.6 g | 9.5 cm |
| | | | WS09 | WS09 SUCESSO folga=10.4cm ang=-0.2 centro=+2.0cm | 146.2 s | 4.0 cm | - | 2.1 cm / 0.3 g | 27.2 cm |
| | | | WS10 | WS10 SUCESSO folga=10.8cm ang=+0.6 centro=-1.1cm | 135.7 s | 4.5 cm | - | 2.3 cm / 0.9 g | 23.0 cm |
| | | | WS09 | WS09 SUCESSO folga=10.3cm ang=-0.9 centro=+0.8cm | 118.9 s | 6.6 cm | - | 1.8 cm / 1.2 g | 22.0 cm |
| | | | WS10 | WS10 SUCESSO folga=10.9cm ang=+1.2 centro=-1.9cm | 131.2 s | 3.4 cm | - | 2.3 cm / 1.2 g | 18.1 cm |
| | | | WS07 | WS07 SUCESSO folga=10.3cm ang=-1.5 centro=+0.6cm | 65.5 s | 6.9 cm | - | 1.3 cm / 1.6 g | 14.3 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 114.7 s | 0.0 cm | - | 6.5 cm / 4.6 g | 17.4 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| t01_ilha_norte | WS10 | 5.44 m | 0 |
| t01_ilha_norte | WS09 | 5.95 m | 0 |
| t01_ilha_norte | WS10 | 5.62 m | 0 |
| t01_ilha_norte | WS09 | 5.71 m | 0 |
| t01_ilha_norte | WS10 | 5.69 m | 0 |
| t01_ilha_norte | WS07 | 2.2 m | 0 |
| t01_ilha_norte | FINISH | 6.13 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| t01_ilha_norte | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
