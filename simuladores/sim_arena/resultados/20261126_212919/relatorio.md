# Simulacao da arena manual - 26/11/2026 21:41

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| t01_ilha_norte | PROBLEMA | 717.1 s | WS10 | WS10 SUCESSO folga=10.2cm ang=-0.5 centro=-0.6cm | 82.0 s | 6.3 cm | - | 1.8 cm / 0.3 g | 7.7 cm |
| | | | WS09 | WS09 SUCESSO folga=10.5cm ang=+1.2 centro=+1.5cm | 112.6 s | 3.3 cm | - | 2.0 cm / 1.1 g | 25.2 cm |
| | | | WS10 | WS10 SUCESSO folga=9.9cm ang=+0.8 centro=+0.2cm | 117.5 s | 6.3 cm | - | 1.5 cm / 0.9 g | 24.4 cm |
| | | | WS09 | WS09 SUCESSO folga=10.4cm ang=+0.5 centro=+1.5cm | 127.1 s | 3.9 cm | - | 2.2 cm / 0.2 g | 22.9 cm |
| | | | WS10 | WS10 SUCESSO folga=10.7cm ang=+0.7 centro=-1.5cm | 122.9 s | 6.5 cm | - | 2.2 cm / 0.9 g | 20.1 cm |
| | | | WS07 | WS07 SUCESSO folga=9.1cm ang=-1.4 centro=-1.4cm | 66.0 s | 7.2 cm | - | 1.4 cm / 1.5 g | 13.2 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 89.0 s | 0.0 cm | - | 11.9 cm / 136.7 g | 21.5 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| t01_ilha_norte | WS10 | 5.63 m | 0 |
| t01_ilha_norte | WS09 | 5.47 m | 0 |
| t01_ilha_norte | WS10 | 5.57 m | 0 |
| t01_ilha_norte | WS09 | 5.04 m | 0 |
| t01_ilha_norte | WS10 | 5.21 m | 0 |
| t01_ilha_norte | WS07 | 2.16 m | 0 |
| t01_ilha_norte | FINISH | 6.05 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| t01_ilha_norte | 14 | 2 | 2 | 1 | 3 | 0 | 0 |
