# Simulacao da arena manual - 24/11/2026 11:50

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s01_oeste_sul | PROBLEMA | 256.7 s | WS01 | WS01 SUCESSO folga=10.6cm ang=-1.4 centro=-1.7cm | 126.0 s | 0.9 cm | - | 1.7 cm / 1.5 g | 37.2 cm |
| | | | WS02 | WS02 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 22.1 s | 0.0 cm | - | 107.2 cm / 10.5 g | 18.5 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 108.6 s | 0.0 cm | - | 4.5 cm / 125.3 g | 23.8 cm |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log |
|---|---|---|---|---|
| s01_oeste_sul | 35 | 2 | 10 | 1 |
