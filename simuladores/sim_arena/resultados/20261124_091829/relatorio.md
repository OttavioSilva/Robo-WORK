# Simulacao da arena manual - 24/11/2026 09:43

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s01_oeste_sul | PROBLEMA | 239.8 s | WS01 | WS01 SUCESSO folga=10.9cm ang=-0.1 centro=+0.9cm | 102.3 s | 5.2 cm | - | 2.1 cm / 0.2 g | 37.4 cm |
| | | | WS02 | WS02 SUCESSO folga=10.4cm ang=-1.4 centro=+0.3cm | 41.1 s | 5.3 cm | - | 2.1 cm / 1.5 g | 17.5 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 96.4 s | 0.0 cm | - | 14.7 cm / 117.6 g | 25.6 cm |
| s02_quina_norte | PROBLEMA | 180.9 s | WS07 | WS07 SUCESSO folga=10.4cm ang=+0.2 centro=+0.3cm | 84.9 s | 3.3 cm | - | 2.0 cm / 0.1 g | 19.9 cm |
| | | | SH03 | SH03 FALHOU encosto: nao consegui alinhar com a mesa (-0.6 g | 52.8 s | 1.2 cm | - | 10.1 cm / 0.8 g | 13.5 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 43.1 s | 2.2 cm | - | 23.5 cm / 98.8 g | 20.9 cm |
| s03_mesa_central | PROBLEMA | 335.9 s | WS06 | WS06 SUCESSO folga=10.6cm ang=-0.2 centro=-0.7cm | 45.2 s | 5.9 cm | - | 2.2 cm / 0.2 g | 8.1 cm |
| | | | WS05 | WS05 FALHOU encosto: nao vejo a face da mesa a frente | 92.2 s | 4.8 cm | - | 4.8 cm / 2.7 g | 60.4 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 198.5 s | 2.7 cm | - | 11.0 cm / 171.4 g | 19.2 cm |
| s04_precision | PROBLEMA | 168.6 s | PP02 | PP02 SUCESSO folga=10.3cm ang=+0.1 centro=-0.9cm | 37.5 s | 9.3 cm | - | 2.5 cm / 0.0 g | 8.2 cm |
| | | | PP01 | PP01 SUCESSO folga=10.3cm ang=+0.9 centro=+0.2cm | 99.1 s | 1.9 cm | - | 1.9 cm / 0.8 g | 40.1 cm |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 32.1 s | 0.0 cm | - | 370.5 cm / 162.8 g | 9.6 cm |
| s05_diagonais | PROBLEMA | 441.8 s | SH04 | SH04 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 57.4 s | 0.0 cm | - | 307.5 cm / 96.5 g | 46.6 cm |
| | | | SH02 | SH02 SUCESSO folga=10.6cm ang=+1.2 centro=-0.8cm | 220.1 s | 0.0 cm | - | 2.7 cm / 1.1 g | 50.4 cm |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 164.3 s | 1.6 cm | - | 123.2 cm / 116.5 g | 66.7 cm |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log |
|---|---|---|---|---|
| s01_oeste_sul | 24 | 4 | 2 | 0 |
| s02_quina_norte | 8 | 2 | 2 | 0 |
| s03_mesa_central | 57 | 4 | 2 | 0 |
| s04_precision | 16 | 2 | 2 | 1 |
| s05_diagonais | 78 | 4 | 2 | 2 |
