# Simulacao da arena manual - 25/11/2026 03:32

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s02_quina_norte | PROBLEMA | 208.6 s | WS07 | WS07 SUCESSO folga=10.7cm ang=+1.3 centro=+1.9cm | 83.5 s | 9.0 cm | - | 2.2 cm / 1.3 g | 32.1 cm |
| | | | SH03 | SH03 SUCESSO folga=10.2cm ang=+0.3 centro=+1.0cm | 84.5 s | 6.6 cm | - | 2.0 cm / 0.3 g | 10.6 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 40.6 s | 0.0 cm | - | 1.8 cm / 113.1 g | 6.7 cm |
| s04_precision | PROBLEMA | 221.1 s | PP02 | PP02 SUCESSO folga=10.5cm ang=+1.1 centro=-1.5cm | 40.0 s | 8.8 cm | - | 2.6 cm / 1.1 g | 9.1 cm |
| | | | PP01 | PP01 SUCESSO folga=10.8cm ang=+0.9 centro=+2.2cm | 112.0 s | 4.8 cm | - | 3.0 cm / 0.9 g | 27.2 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 69.1 s | 0.0 cm | - | 19.4 cm / 174.3 g | 28.6 cm |
| s05_diagonais | PROBLEMA | 243.8 s | SH04 | SEM RESPOSTA (timeout 240 s) | 243.8 s | 4.3 cm | - | 13.3 cm / 39.7 g | 537.9 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| s02_quina_norte | WS07 | 3.53 m | 0 |
| s02_quina_norte | SH03 | 4.12 m | 0 |
| s02_quina_norte | FINISH | 4.66 m | 0 |
| s04_precision | PP02 | 5.59 m | 0 |
| s04_precision | PP01 | 5.5 m | 0 |
| s04_precision | FINISH | 6.52 m | 0 |
| s05_diagonais | SH04 | 12.04 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| s02_quina_norte | 34 | 2 | 2 | 1 | 0 | 1 | 1 |
| s04_precision | 8 | 2 | 2 | 0 | 0 | 0 | 0 |
| s05_diagonais | 69 | 4 | 2 | 1 | 0 | 1 | 1 |
