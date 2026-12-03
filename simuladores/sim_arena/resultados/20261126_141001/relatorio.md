# Simulacao da arena manual - 26/11/2026 15:46

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r01_direita | OK | 446.1 s | WS05 | WS05 SUCESSO folga=10.7cm ang=+0.7 centro=+0.8cm | 71.4 s | 3.9 cm | - | 2.3 cm / 0.6 g | 18.4 cm |
| | | | WS04 | WS04 SUCESSO folga=10.4cm ang=+1.0 centro=-2.4cm | 147.4 s | 5.0 cm | - | 6.1 cm / 1.2 g | 27.8 cm |
| | | | WS03 | WS03 SUCESSO folga=10.7cm ang=-0.5 centro=+1.7cm | 128.8 s | 6.8 cm | - | 6.6 cm / 0.8 g | 46.9 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 98.5 s | 6.8 cm | - | 3.8 cm / 0.3 g | 13.9 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r01_direita | WS05 | 3.64 m | 0 |
| r01_direita | WS04 | 6.24 m | 0 |
| r01_direita | WS03 | 5.42 m | 0 |
| r01_direita | FINISH | 4.6 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r01_direita | 35 | 12 | 2 | 0 | 0 | 2 | 2 |
