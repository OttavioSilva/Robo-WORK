# Simulacao da arena manual - 26/11/2026 14:07

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r01_direita | PROBLEMA | 405.1 s | WS05 | WS05 SUCESSO folga=9.6cm ang=+0.5 centro=-0.5cm | 60.3 s | 8.4 cm | - | 2.0 cm / 0.4 g | 13.8 cm |
| | | | WS04 | WS04 SUCESSO folga=10.5cm ang=+0.7 centro=-2.0cm | 100.8 s | 7.4 cm | - | 5.9 cm / 0.9 g | 37.7 cm |
| | | | WS03 | WS03 SUCESSO folga=10.5cm ang=+1.2 centro=-0.3cm | 148.4 s | 0.0 cm | - | 6.8 cm / 0.8 g | 47.4 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 95.7 s | 6.2 cm | - | 4.5 cm / 1.9 g | 14.2 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r01_direita | WS05 | 3.56 m | 0 |
| r01_direita | WS04 | 5.07 m | 0 |
| r01_direita | WS03 | 4.86 m | 0 |
| r01_direita | FINISH | 4.23 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r01_direita | 20 | 4 | 2 | 1 | 0 | 1 | 1 |
