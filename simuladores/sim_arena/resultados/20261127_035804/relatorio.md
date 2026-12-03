# Simulacao da arena manual - 27/11/2026 04:13

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r07 | PROBLEMA | 879.9 s | WS06 | WS06 SUCESSO folga=9.4cm ang=-1.6 centro=-3.1cm | 52.5 s | 7.2 cm | - | 1.7 cm / 1.6 g | 14.2 cm |
| | | | WS09 | WS09 SUCESSO folga=10.5cm ang=+1.1 centro=+1.7cm | 76.0 s | 7.0 cm | - | 2.0 cm / 0.9 g | 19.1 cm |
| | | | WS05 | WS05 SUCESSO folga=10.3cm ang=+1.4 centro=+3.2cm | 92.5 s | 7.1 cm | - | 3.5 cm / 1.5 g | 17.5 cm |
| | | | WS04 | WS04 SUCESSO folga=8.9cm ang=+0.2 centro=-1.1cm | 67.5 s | 6.1 cm | - | 5.1 cm / 0.3 g | 25.2 cm |
| | | | WS01 | WS01 SUCESSO folga=10.0cm ang=+1.3 centro=-2.6cm | 86.1 s | 2.9 cm | - | 2.7 cm / 1.3 g | 21.1 cm |
| | | | WS03 | WS03 SUCESSO folga=10.4cm ang=+1.4 centro=+3.9cm | 53.8 s | 7.4 cm | - | 4.2 cm / 1.3 g | 14.4 cm |
| | | | WS07 | WS07 SUCESSO folga=7.7cm ang=+0.4 centro=+1.2cm | 74.2 s | 6.5 cm | - | 2.6 cm / 0.4 g | 12.3 cm |
| | | | WS02 | WS02 SUCESSO folga=10.4cm ang=+1.2 centro=+3.5cm | 100.1 s | 6.5 cm | - | 4.2 cm / 1.2 g | 18.7 cm |
| | | | WS09 | WS09 SUCESSO folga=9.9cm ang=+0.3 centro=+2.6cm | 176.6 s | 0.0 cm | - | 2.4 cm / 0.2 g | 32.6 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 100.6 s | 4.4 cm | - | 8.7 cm / 177.6 g | 17.3 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r07 | WS06 | 3.17 m | 0 |
| r07 | WS09 | 4.31 m | 0 |
| r07 | WS05 | 5.28 m | 0 |
| r07 | WS04 | 3.77 m | 0 |
| r07 | WS01 | 5.39 m | 0 |
| r07 | WS03 | 2.28 m | 0 |
| r07 | WS07 | 6.36 m | 0 |
| r07 | WS02 | 8.25 m | 0 |
| r07 | WS09 | 11.61 m | 0 |
| r07 | FINISH | 6.51 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r07 | 21 | 5 | 2 | 1 | 3 | 2 | 2 |
