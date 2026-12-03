# Simulacao da arena manual - 27/11/2026 05:01

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r10 | OK | 913.9 s | WS01 | WS01 SUCESSO folga=10.1cm ang=+0.3 centro=+3.9cm | 54.0 s | 8.9 cm | - | 3.3 cm / 0.3 g | 22.5 cm |
| | | | WS09 | WS09 SUCESSO folga=10.6cm ang=-0.3 centro=+1.2cm | 126.7 s | 5.0 cm | - | 2.2 cm / 0.5 g | 21.9 cm |
| | | | WS01 | WS01 SUCESSO folga=10.8cm ang=+0.7 centro=+0.6cm | 175.6 s | 6.2 cm | - | 3.2 cm / 0.6 g | 72.9 cm |
| | | | WS06 | WS06 SUCESSO folga=10.1cm ang=+0.6 centro=+0.8cm | 109.9 s | 2.6 cm | - | 2.7 cm / 0.5 g | 26.3 cm |
| | | | WS05 | WS05 SUCESSO folga=10.2cm ang=+0.6 centro=-1.1cm | 95.4 s | 1.5 cm | - | 1.9 cm / 0.6 g | 28.7 cm |
| | | | WS03 | WS03 SUCESSO folga=10.4cm ang=+0.6 centro=+3.3cm | 66.0 s | 6.7 cm | - | 4.4 cm / 0.3 g | 19.6 cm |
| | | | WS08 | WS08 SUCESSO folga=9.3cm ang=-0.5 centro=-0.8cm | 84.5 s | 8.1 cm | - | 1.3 cm / 0.4 g | 13.8 cm |
| | | | WS07 | WS07 SUCESSO folga=10.4cm ang=+0.8 centro=+4.5cm | 44.5 s | 8.1 cm | - | 4.3 cm / 0.8 g | 18.0 cm |
| | | | WS05 | WS05 SUCESSO folga=10.5cm ang=+0.6 centro=-2.4cm | 113.5 s | 2.9 cm | - | 2.9 cm / 0.6 g | 25.9 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 43.9 s | 9.1 cm | - | 4.6 cm / 177.7 g | 12.1 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r10 | WS01 | 2.76 m | 0 |
| r10 | WS09 | 10.57 m | 0 |
| r10 | WS01 | 9.18 m | 0 |
| r10 | WS06 | 5.61 m | 0 |
| r10 | WS05 | 3.87 m | 0 |
| r10 | WS03 | 3.02 m | 0 |
| r10 | WS08 | 8.1 m | 0 |
| r10 | WS07 | 2.25 m | 0 |
| r10 | WS05 | 5.72 m | 0 |
| r10 | FINISH | 3.31 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r10 | 7 | 2 | 2 | 0 | 0 | 0 | 0 |
