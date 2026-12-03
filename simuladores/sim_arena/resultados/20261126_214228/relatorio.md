# Simulacao da arena manual - 26/11/2026 22:08

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| t01_ilha_norte | OK | 680.9 s | WS10 | WS10 SUCESSO folga=9.7cm ang=-0.6 centro=-1.1cm | 79.2 s | 5.6 cm | - | 1.2 cm / 0.5 g | 10.5 cm |
| | | | WS09 | WS09 SUCESSO folga=10.7cm ang=-0.7 centro=+2.5cm | 103.9 s | 7.4 cm | - | 2.2 cm / 1.0 g | 22.6 cm |
| | | | WS10 | WS10 SUCESSO folga=10.6cm ang=+0.7 centro=-2.1cm | 116.7 s | 7.4 cm | - | 2.5 cm / 0.7 g | 22.9 cm |
| | | | WS09 | WS09 SUCESSO folga=10.3cm ang=+0.4 centro=+1.5cm | 124.5 s | 7.4 cm | - | 1.9 cm / 0.2 g | 27.1 cm |
| | | | WS10 | WS10 SUCESSO folga=10.6cm ang=+1.3 centro=-2.5cm | 115.8 s | 6.4 cm | - | 2.2 cm / 1.4 g | 25.3 cm |
| | | | WS07 | WS07 SUCESSO folga=9.0cm ang=-1.3 centro=-0.3cm | 59.5 s | 7.2 cm | - | 0.3 cm / 1.3 g | 12.7 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 81.4 s | 2.9 cm | - | 8.8 cm / 175.5 g | 19.4 cm |
| t03_norte_sul | PROBLEMA | 823.1 s | WS07 | WS07 SUCESSO folga=8.7cm ang=+0.4 centro=+3.9cm | 69.9 s | 7.4 cm | - | 2.1 cm / 0.4 g | 13.4 cm |
| | | | WS03 | WS03 SUCESSO folga=10.4cm ang=+0.3 centro=+1.5cm | 102.4 s | 5.9 cm | - | 6.9 cm / 0.1 g | 15.2 cm |
| | | | WS07 | WS07 SUCESSO folga=7.4cm ang=+0.0 centro=-0.8cm | 209.7 s | 5.7 cm | - | 3.3 cm / 0.0 g | 47.9 cm |
| | | | WS03 | WS03 SUCESSO folga=10.8cm ang=-0.4 centro=+1.5cm | 169.1 s | 6.4 cm | - | 6.5 cm / 0.7 g | 25.4 cm |
| | | | WS05 | WS05 SUCESSO folga=10.8cm ang=+0.4 centro=-0.4cm | 85.1 s | 3.2 cm | - | 2.4 cm / 0.5 g | 28.7 cm |
| | | | WS07 | WS07 SUCESSO folga=10.1cm ang=-0.1 centro=+1.2cm | 105.6 s | 0.0 cm | - | 1.3 cm / 0.1 g | 40.2 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 81.4 s | 2.5 cm | - | 8.0 cm / 179.8 g | 17.1 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| t01_ilha_norte | WS10 | 5.66 m | 0 |
| t01_ilha_norte | WS09 | 5.87 m | 0 |
| t01_ilha_norte | WS10 | 5.59 m | 0 |
| t01_ilha_norte | WS09 | 5.51 m | 0 |
| t01_ilha_norte | WS10 | 5.72 m | 0 |
| t01_ilha_norte | WS07 | 2.15 m | 0 |
| t01_ilha_norte | FINISH | 5.36 m | 0 |
| t03_norte_sul | WS07 | 5.42 m | 0 |
| t03_norte_sul | WS03 | 6.92 m | 0 |
| t03_norte_sul | WS07 | 7.74 m | 0 |
| t03_norte_sul | WS03 | 9.74 m | 0 |
| t03_norte_sul | WS05 | 3.06 m | 0 |
| t03_norte_sul | WS07 | 5.49 m | 0 |
| t03_norte_sul | FINISH | 5.55 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| t01_ilha_norte | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| t03_norte_sul | 21 | 7 | 2 | 0 | 0 | 1 | 1 |
