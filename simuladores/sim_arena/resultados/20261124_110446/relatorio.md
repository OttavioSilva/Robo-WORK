# Simulacao da arena manual - 24/11/2026 11:20

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s01_oeste_sul | OK | 226.7 s | WS01 | WS01 SUCESSO folga=10.0cm ang=+0.2 centro=+0.4cm | 86.6 s | 5.9 cm | - | 1.4 cm / 0.1 g | 35.4 cm |
| | | | WS02 | WS02 SUCESSO folga=10.0cm ang=+0.1 centro=+0.6cm | 39.8 s | 6.2 cm | - | 2.6 cm / 0.0 g | 14.4 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 100.3 s | 4.2 cm | - | 14.1 cm / 178.8 g | 31.2 cm |
| s04_precision | PROBLEMA | 224.2 s | PP02 | PP02 SUCESSO folga=10.3cm ang=+0.1 centro=-1.1cm | 40.8 s | 7.5 cm | - | 2.6 cm / 0.1 g | 10.1 cm |
| | | | PP01 | PP01 SUCESSO folga=8.4cm ang=+0.1 centro=+2.7cm | 72.6 s | 6.3 cm | - | 1.5 cm / 0.1 g | 35.4 cm |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 110.8 s | 0.0 cm | - | 60.3 cm / 100.3 g | 23.2 cm |
| s05_diagonais | PROBLEMA | 121.4 s | SH04 | SH04 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 27.9 s | 1.2 cm | - | 446.0 cm / 39.6 g | 182.7 cm |
| | | | SH02 | SH02 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 59.4 s | 0.6 cm | - | 556.0 cm / 29.7 g | 304.9 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 34.2 s | 0.6 cm | - | 9.8 cm / 171.0 g | 12.6 cm |
| s06_ilhas | PROBLEMA | 284.5 s | WS10 | WS10 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 128.3 s | 4.2 cm | - | 192.7 cm / 87.0 g | 745.1 cm |
| | | | WS09 | WS09 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 38.3 s | 38.5 cm | - | 131.6 cm / 86.3 g | 228.3 cm |
| | | | WS04 | WS04 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 34.0 s | 13.8 cm | - | 499.9 cm / 19.1 g | 414.0 cm |
| | | | WS03 | WS03 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 39.7 s | 0.0 cm | - | 245.3 cm / 32.9 g | 81.4 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 44.4 s | 0.0 cm | - | 7.8 cm / 112.8 g | 23.7 cm |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log |
|---|---|---|---|---|
| s01_oeste_sul | 25 | 2 | 9 | 0 |
| s04_precision | 40 | 2 | 5 | 1 |
| s05_diagonais | 14 | 2 | 2 | 2 |
| s06_ilhas | 19 | 2 | 2 | 2 |
