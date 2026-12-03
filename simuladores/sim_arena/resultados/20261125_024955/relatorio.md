# Simulacao da arena manual - 25/11/2026 03:19

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s01_oeste_sul | OK | 213.4 s | WS01 | WS01 SUCESSO folga=10.5cm ang=+0.9 centro=-1.2cm | 91.8 s | 3.3 cm | - | 2.0 cm / 0.9 g | 29.2 cm |
| | | | WS02 | WS02 SUCESSO folga=10.6cm ang=-0.5 centro=+0.7cm | 45.3 s | 8.9 cm | - | 2.1 cm / 0.6 g | 19.1 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 76.3 s | 5.6 cm | - | 6.4 cm / 140.7 g | 26.0 cm |
| s02_quina_norte | OK | 218.9 s | WS07 | WS07 SUCESSO folga=10.8cm ang=+0.5 centro=+1.8cm | 79.9 s | 9.5 cm | - | 2.1 cm / 0.4 g | 28.9 cm |
| | | | SH03 | SH03 SUCESSO folga=10.6cm ang=-0.0 centro=+0.9cm | 55.6 s | 5.6 cm | - | 2.4 cm / 0.0 g | 12.7 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 83.4 s | 6.9 cm | - | 8.3 cm / 120.3 g | 7.3 cm |
| s03_mesa_central | OK | 240.9 s | WS06 | WS06 SUCESSO folga=10.3cm ang=-0.0 centro=-1.3cm | 46.5 s | 9.3 cm | - | 2.3 cm / 0.1 g | 13.0 cm |
| | | | WS05 | WS05 SUCESSO folga=10.0cm ang=-1.6 centro=-1.3cm | 93.7 s | 6.7 cm | - | 2.2 cm / 1.5 g | 51.7 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 100.7 s | 6.2 cm | - | 25.5 cm / 152.0 g | 35.3 cm |
| s04_precision | PROBLEMA | 263.4 s | PP02 | PP02 SUCESSO folga=10.2cm ang=+0.8 centro=-0.9cm | 42.3 s | 7.5 cm | - | 2.0 cm / 0.8 g | 9.4 cm |
| | | | PP01 | PP01 SUCESSO folga=10.4cm ang=+0.3 centro=+1.4cm | 128.5 s | 4.9 cm | - | 2.7 cm / 0.3 g | 32.1 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 92.6 s | 0.0 cm | - | 7.6 cm / 137.7 g | 41.7 cm |
| s05_diagonais | PROBLEMA | 243.7 s | SH04 | SH04 SUCESSO folga=10.9cm ang=+0.1 centro=+1.4cm | 243.7 s | 1.6 cm | - | 2.6 cm / 0.1 g | 441.0 cm |
| s06_ilhas | PROBLEMA | 428.1 s | WS10 | WS10 SUCESSO folga=10.8cm ang=-0.1 centro=-0.4cm | 75.0 s | 6.9 cm | - | 2.3 cm / 0.0 g | 349.5 cm |
| | | | WS09 | WS09 SUCESSO folga=9.8cm ang=+0.5 centro=+1.5cm | 109.4 s | 6.8 cm | - | 1.5 cm / 0.3 g | 35.0 cm |
| | | | WS04 | SEM RESPOSTA (timeout 240 s) | 243.7 s | 3.8 cm | - | 43.7 cm / 30.5 g | 31.3 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| s01_oeste_sul | WS01 | 5.87 m | 0 |
| s01_oeste_sul | WS02 | 2.35 m | 0 |
| s01_oeste_sul | FINISH | 6.7 m | 0 |
| s02_quina_norte | WS07 | 3.25 m | 0 |
| s02_quina_norte | SH03 | 3.44 m | 0 |
| s02_quina_norte | FINISH | 5.07 m | 0 |
| s03_mesa_central | WS06 | 2.88 m | 0 |
| s03_mesa_central | WS05 | 5.16 m | 0 |
| s03_mesa_central | FINISH | 4.97 m | 0 |
| s04_precision | PP02 | 5.62 m | 0 |
| s04_precision | PP01 | 5.41 m | 0 |
| s04_precision | FINISH | 6.92 m | 0 |
| s05_diagonais | SH04 | 9.9 m | 0 |
| s06_ilhas | WS10 | 3.02 m | 0 |
| s06_ilhas | WS09 | 4.89 m | 0 |
| s06_ilhas | WS04 | 9.15 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| s01_oeste_sul | 19 | 4 | 2 | 0 | 0 | 0 | 0 |
| s02_quina_norte | 40 | 2 | 2 | 0 | 0 | 0 | 0 |
| s03_mesa_central | 28 | 4 | 2 | 0 | 0 | 0 | 0 |
| s04_precision | 17 | 2 | 2 | 1 | 0 | 1 | 1 |
| s05_diagonais | 60 | 7 | 2 | 2 | 4 | 3 | 4 |
| s06_ilhas | 80 | 8 | 5 | 1 | 0 | 1 | 1 |
