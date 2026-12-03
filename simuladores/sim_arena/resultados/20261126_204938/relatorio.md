# Simulacao da arena manual - 26/11/2026 21:12

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| t01_ilha_norte | PROBLEMA | 834.9 s | WS10 | WS10 SUCESSO folga=10.7cm ang=-0.7 centro=-1.3cm | 96.6 s | 7.1 cm | - | 2.3 cm / 0.5 g | 12.4 cm |
| | | | WS09 | WS09 SUCESSO folga=10.2cm ang=-1.9 centro=+0.2cm | 120.1 s | 6.0 cm | - | 1.7 cm / 2.1 g | 20.7 cm |
| | | | WS10 | WS10 SUCESSO folga=10.6cm ang=+0.6 centro=-1.5cm | 142.2 s | 5.5 cm | - | 2.1 cm / 0.8 g | 21.1 cm |
| | | | WS09 | WS09 SUCESSO folga=10.3cm ang=+1.1 centro=-0.2cm | 140.5 s | 0.0 cm | - | 1.8 cm / 1.1 g | 36.1 cm |
| | | | WS10 | WS10 SUCESSO folga=9.6cm ang=+0.5 centro=-3.2cm | 173.9 s | 1.7 cm | - | 1.3 cm / 0.6 g | 64.0 cm |
| | | | WS07 | WS07 SUCESSO folga=10.5cm ang=+0.0 centro=-0.9cm | 54.6 s | 7.2 cm | - | 2.6 cm / 0.0 g | 10.2 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 107.0 s | 0.0 cm | - | 3.8 cm / 177.3 g | 17.7 cm |
| t02_oeste_centro | PROBLEMA | 478.3 s | WS01 | WS01 SUCESSO folga=10.0cm ang=-0.4 centro=+1.7cm | 70.5 s | 8.7 cm | - | 1.0 cm / 0.5 g | 18.4 cm |
| | | | WS05 | WS05 SUCESSO folga=10.9cm ang=+0.0 centro=-1.4cm | 83.6 s | 5.3 cm | - | 2.4 cm / 0.1 g | 11.0 cm |
| | | | WS01 | WS01 FALHOU erro: LiDAR parado ha 60 s: desisti | 74.9 s | 9.8 cm | - | 255.9 cm / 3.5 g | 4.5 cm |
| | | | WS06 | WS06 FALHOU erro: LiDAR parado ha 60 s: desisti | 62.3 s | 30.7 cm | - | 163.3 cm / 93.5 g | - |
| | | | WS05 | WS05 FALHOU erro: LiDAR parado ha 60 s: desisti | 62.3 s | 30.7 cm | - | 28.3 cm / 86.5 g | - |
| | | | WS01 | WS01 FALHOU erro: LiDAR parado ha 60 s: desisti | 62.3 s | 30.7 cm | - | 255.9 cm / 3.5 g | - |
| | | | FINISH | FINISH FALHOU erro: LiDAR parado ha 60 s: desisti | 62.5 s | 30.7 cm | - | 287.4 cm / 176.5 g | - |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| t01_ilha_norte | WS10 | 5.62 m | 0 |
| t01_ilha_norte | WS09 | 5.69 m | 0 |
| t01_ilha_norte | WS10 | 5.75 m | 0 |
| t01_ilha_norte | WS09 | 5.14 m | 0 |
| t01_ilha_norte | WS10 | 5.87 m | 0 |
| t01_ilha_norte | WS07 | 2.0 m | 0 |
| t01_ilha_norte | FINISH | 6.01 m | 0 |
| t02_oeste_centro | WS01 | 2.84 m | 0 |
| t02_oeste_centro | WS05 | 4.05 m | 0 |
| t02_oeste_centro | WS01 | 0.26 m | 0 |
| t02_oeste_centro | WS06 | 0 m | 0 |
| t02_oeste_centro | WS05 | 0 m | 0 |
| t02_oeste_centro | WS01 | 0 m | 0 |
| t02_oeste_centro | FINISH | 0 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| t01_ilha_norte | 14 | 4 | 2 | 0 | 0 | 0 | 0 |
| t02_oeste_centro | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
