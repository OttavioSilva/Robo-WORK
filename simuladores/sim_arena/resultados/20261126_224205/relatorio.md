# Simulacao da arena manual - 27/11/2026 00:02

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| t03_norte_sul | OK | 718.6 s | WS07 | WS07 SUCESSO folga=10.1cm ang=+0.3 centro=-0.2cm | 74.7 s | 8.9 cm | - | 1.7 cm / 0.3 g | 13.7 cm |
| | | | WS03 | WS03 SUCESSO folga=10.7cm ang=+1.1 centro=+1.4cm | 90.2 s | 6.3 cm | - | 6.2 cm / 0.9 g | 23.3 cm |
| | | | WS07 | WS07 SUCESSO folga=9.6cm ang=+0.6 centro=nd | 182.4 s | 5.6 cm | - | 1.4 cm / 0.5 g | 69.2 cm |
| | | | WS03 | WS03 SUCESSO folga=9.7cm ang=-1.1 centro=+1.4cm | 125.3 s | 6.7 cm | - | 6.1 cm / 1.3 g | 29.1 cm |
| | | | WS05 | WS05 SUCESSO folga=9.6cm ang=+0.9 centro=-1.2cm | 80.6 s | 4.6 cm | - | 1.7 cm / 0.8 g | 32.7 cm |
| | | | WS07 | WS07 SUCESSO folga=7.8cm ang=+0.1 centro=+0.6cm | 84.8 s | 6.8 cm | - | 1.2 cm / 0.0 g | 15.1 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 80.6 s | 6.8 cm | - | 14.0 cm / 179.1 g | 19.5 cm |
| t04_ilhas | PROBLEMA | 361.8 s | WS03 | WS03 SUCESSO folga=10.4cm ang=-0.6 centro=+0.2cm | 88.0 s | 6.2 cm | - | 6.1 cm / 1.0 g | 14.0 cm |
| | | | WS10 | SEM RESPOSTA (timeout 240 s) | 273.7 s | 0.0 cm | - | 150.8 cm / 88.1 g | 70.0 cm |
| t05_shelf_pp | PROBLEMA | 1005.5 s | SH03 | SH03 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 179.5 s | 19.8 cm | - | 289.5 cm / 72.1 g | 76.4 cm |
| | | | WS06 | WS06 FALHOU encosto: nao vejo a face da mesa a frente | 231.4 s | 21.5 cm | - | 84.7 cm / 3.6 g | 82.6 cm |
| | | | PP02 | PP02 FALHOU encosto: nao vejo a face da mesa a frente | 70.8 s | 21.1 cm | - | 160.8 cm / 34.9 g | 152.3 cm |
| | | | WS06 | WS06 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 160.3 s | 23.5 cm | - | 57.5 cm / 123.0 g | 168.5 cm |
| | | | SH03 | SH03 SUCESSO folga=10.4cm ang=+1.0 centro=+1.7cm | 181.5 s | 2.2 cm | - | 2.8 cm / 1.0 g | 48.9 cm |
| | | | PP02 | PP02 FALHOU encosto: nao vejo a face da mesa a frente | 102.9 s | 8.8 cm | - | 78.7 cm / 2.2 g | 71.1 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 79.2 s | 0.3 cm | - | 11.1 cm / 179.2 g | 68.2 cm |
| t06_curto | PROBLEMA | - s | - | Nav2 nao ficou ativo (veja t06_curto_nav.log) | | | | | |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| t03_norte_sul | WS07 | 5.3 m | 0 |
| t03_norte_sul | WS03 | 6.36 m | 0 |
| t03_norte_sul | WS07 | 7.25 m | 0 |
| t03_norte_sul | WS03 | 7.02 m | 0 |
| t03_norte_sul | WS05 | 3.17 m | 0 |
| t03_norte_sul | WS07 | 5.74 m | 0 |
| t03_norte_sul | FINISH | 5.37 m | 0 |
| t04_ilhas | WS03 | 5.5 m | 0 |
| t04_ilhas | WS10 | 4.62 m | 0 |
| t05_shelf_pp | SH03 | 2.32 m | 0 |
| t05_shelf_pp | WS06 | 1.62 m | 0 |
| t05_shelf_pp | PP02 | 2.67 m | 0 |
| t05_shelf_pp | WS06 | 1.1 m | 0 |
| t05_shelf_pp | SH03 | 6.57 m | 0 |
| t05_shelf_pp | PP02 | 6.03 m | 0 |
| t05_shelf_pp | FINISH | 6.83 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| t03_norte_sul | 14 | 4 | 2 | 0 | 0 | 0 | 0 |
| t04_ilhas | 7 | 0 | 2 | 11 | 0 | 7 | 8 |
| t05_shelf_pp | 51 | 2 | 2 | 19 | 0 | 17 | 25 |
| t06_curto | - | - | - | - | - | - | - |
