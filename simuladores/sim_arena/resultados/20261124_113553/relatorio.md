# Simulacao da arena manual - 24/11/2026 11:44

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s04_precision | PROBLEMA | 162.3 s | PP02 | PP02 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 21.2 s | 18.0 cm | - | 190.8 cm / 0.3 g | 9.1 cm |
| | | | PP01 | PP01 SUCESSO folga=10.9cm ang=+1.6 centro=+0.2cm | 66.1 s | 2.9 cm | - | 3.0 cm / 1.6 g | 25.8 cm |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 75.0 s | 0.0 cm | - | 121.4 cm / 120.8 g | 300.9 cm |
| s05_diagonais | PROBLEMA | 273.5 s | SH04 | SH04 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 85.6 s | 0.0 cm | - | 126.0 cm / 72.5 g | 302.8 cm |
| | | | SH02 | SH02 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 52.6 s | 0.3 cm | - | 176.7 cm / 70.0 g | 477.3 cm |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 135.3 s | 2.7 cm | - | 188.8 cm / 144.5 g | 20.8 cm |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log |
|---|---|---|---|---|
| s04_precision | 0 | 0 | 2 | 2 |
| s05_diagonais | 35 | 4 | 2 | 2 |
