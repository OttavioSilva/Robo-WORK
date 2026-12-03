# Simulacao da arena manual - 27/11/2026 03:21

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r04 | OK | 887.6 s | WS04 | WS04 SUCESSO folga=9.2cm ang=+0.3 centro=+0.0cm | 80.6 s | 3.5 cm | - | 7.2 cm / 0.7 g | 15.8 cm |
| | | | WS10 | WS10 SUCESSO folga=10.1cm ang=+0.5 centro=-1.7cm | 122.2 s | 2.9 cm | - | 1.6 cm / 0.7 g | 17.4 cm |
| | | | WS03 | WS03 SUCESSO folga=10.6cm ang=+0.9 centro=+0.5cm | 106.8 s | 3.6 cm | - | 6.3 cm / 0.5 g | 16.9 cm |
| | | | WS08 | WS08 SUCESSO folga=10.6cm ang=+0.6 centro=-1.0cm | 89.4 s | 7.6 cm | - | 2.8 cm / 0.6 g | 15.0 cm |
| | | | WS05 | WS05 SUCESSO folga=10.6cm ang=+0.7 centro=-2.2cm | 120.6 s | 2.5 cm | - | 2.8 cm / 0.6 g | 30.0 cm |
| | | | WS03 | WS03 SUCESSO folga=10.5cm ang=+0.5 centro=-0.2cm | 63.7 s | 2.1 cm | - | 7.4 cm / 0.3 g | 16.0 cm |
| | | | WS06 | WS06 SUCESSO folga=9.9cm ang=+0.5 centro=+0.8cm | 74.5 s | 6.4 cm | - | 2.8 cm / 0.6 g | 14.6 cm |
| | | | WS08 | WS08 SUCESSO folga=10.3cm ang=-0.2 centro=+1.2cm | 77.2 s | 8.6 cm | - | 2.2 cm / 0.2 g | 22.6 cm |
| | | | WS10 | WS10 SUCESSO folga=10.3cm ang=-0.3 centro=-3.1cm | 66.4 s | 7.2 cm | - | 2.9 cm / 0.2 g | 17.6 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 86.2 s | 9.2 cm | - | 6.3 cm / 179.4 g | 16.9 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r04 | WS04 | 6.64 m | 0 |
| r04 | WS10 | 9.63 m | 0 |
| r04 | WS03 | 5.72 m | 0 |
| r04 | WS08 | 8.26 m | 0 |
| r04 | WS05 | 7.31 m | 0 |
| r04 | WS03 | 2.93 m | 0 |
| r04 | WS06 | 4.52 m | 0 |
| r04 | WS08 | 5.63 m | 0 |
| r04 | WS10 | 4.05 m | 0 |
| r04 | FINISH | 5.3 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r04 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
