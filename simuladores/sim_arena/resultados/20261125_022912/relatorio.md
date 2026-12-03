# Simulacao da arena manual - 25/11/2026 02:45

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s01_oeste_sul | OK | 237.2 s | WS01 | WS01 SUCESSO folga=10.5cm ang=+0.9 centro=+1.0cm | 109.8 s | 6.3 cm | - | 2.1 cm / 0.9 g | 49.7 cm |
| | | | WS02 | WS02 SUCESSO folga=10.6cm ang=+0.6 centro=+1.5cm | 39.6 s | 9.0 cm | - | 2.6 cm / 0.5 g | 17.4 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 87.8 s | 7.8 cm | - | 6.7 cm / 109.2 g | 22.0 cm |
| s02_quina_norte | OK | 184.0 s | WS07 | WS07 SUCESSO folga=10.8cm ang=+0.7 centro=+0.4cm | 45.5 s | 9.2 cm | - | 2.1 cm / 0.7 g | 21.8 cm |
| | | | SH03 | SH03 SUCESSO folga=10.0cm ang=+0.6 centro=+0.9cm | 83.2 s | 6.5 cm | - | 1.5 cm / 0.6 g | 14.3 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 55.3 s | 8.7 cm | - | 9.8 cm / 4.1 g | 9.3 cm |
| s03_mesa_central | PROBLEMA | 189.5 s | WS06 | WS06 SUCESSO folga=10.3cm ang=-1.6 centro=-0.1cm | 41.7 s | 8.4 cm | - | 1.8 cm / 1.6 g | 10.1 cm |
| | | | WS05 | WS05 SUCESSO folga=10.6cm ang=+0.1 centro=-1.7cm | 112.4 s | 5.4 cm | - | 2.6 cm / 0.1 g | 126.7 cm |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 35.4 s | 1.2 cm | - | 123.6 cm / 160.6 g | 16.6 cm |
| s04_precision | OK | 258.0 s | PP02 | PP02 SUCESSO folga=10.0cm ang=+0.9 centro=-1.3cm | 43.1 s | 8.5 cm | - | 1.8 cm / 0.8 g | 13.0 cm |
| | | | PP01 | PP01 SUCESSO folga=8.4cm ang=-0.3 centro=+1.5cm | 90.2 s | 5.4 cm | - | 0.7 cm / 0.2 g | 60.1 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 124.6 s | 5.1 cm | - | 15.3 cm / 3.3 g | 341.5 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| s01_oeste_sul | WS01 | 5.14 m | 0 |
| s01_oeste_sul | WS02 | 2.09 m | 0 |
| s01_oeste_sul | FINISH | 6.65 m | 0 |
| s02_quina_norte | WS07 | 2.19 m | 0 |
| s02_quina_norte | SH03 | 4.05 m | 0 |
| s02_quina_norte | FINISH | 4.6 m | 0 |
| s03_mesa_central | WS06 | 2.7 m | 0 |
| s03_mesa_central | WS05 | 5.84 m | 0 |
| s03_mesa_central | FINISH | 1.92 m | 0 |
| s04_precision | PP02 | 5.6 m | 0 |
| s04_precision | PP01 | 4.25 m | 0 |
| s04_precision | FINISH | 7.23 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| s01_oeste_sul | 16 | 4 | 2 | 0 | 0 | 0 | 0 |
| s02_quina_norte | 26 | 2 | 2 | 1 | 0 | 0 | 0 |
| s03_mesa_central | 17 | 2 | 2 | 1 | 0 | 0 | 0 |
| s04_precision | 41 | 2 | 2 | 0 | 0 | 0 | 0 |
