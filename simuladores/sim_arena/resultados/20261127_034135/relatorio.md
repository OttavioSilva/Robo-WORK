# Simulacao da arena manual - 27/11/2026 03:58

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r06 | PROBLEMA | 946.1 s | WS02 | WS02 SUCESSO folga=10.5cm ang=+0.9 centro=+2.3cm | 89.4 s | 9.0 cm | - | 2.8 cm / 0.9 g | 16.4 cm |
| | | | WS09 | WS09 FALHOU encosto: nao consegui alinhar com a mesa (3.5 gr | 222.2 s | 3.6 cm | - | 13.7 cm / 3.4 g | 22.3 cm |
| | | | WS03 | WS03 SUCESSO folga=10.4cm ang=+1.6 centro=+0.5cm | 119.3 s | 2.9 cm | - | 7.2 cm / 1.2 g | 19.1 cm |
| | | | WS02 | WS02 SUCESSO folga=9.0cm ang=-1.3 centro=nd | 64.7 s | 6.5 cm | - | 2.1 cm / 1.3 g | 16.0 cm |
| | | | WS03 | WS03 SUCESSO folga=10.9cm ang=+0.6 centro=+2.8cm | 63.7 s | 7.2 cm | - | 4.6 cm / 0.3 g | 13.2 cm |
| | | | WS01 | WS01 SUCESSO folga=8.0cm ang=+0.0 centro=+2.9cm | 37.7 s | 6.9 cm | - | 2.1 cm / 0.1 g | 14.6 cm |
| | | | WS02 | WS02 SUCESSO folga=10.5cm ang=+1.2 centro=+1.6cm | 58.0 s | 6.9 cm | - | 3.1 cm / 1.2 g | 22.4 cm |
| | | | WS06 | WS06 SUCESSO folga=10.6cm ang=+2.7 centro=+3.3cm | 120.7 s | 0.4 cm | - | 3.0 cm / 2.7 g | 32.0 cm |
| | | | WS04 | WS04 SUCESSO folga=9.3cm ang=+0.4 centro=-0.6cm | 83.8 s | 3.3 cm | - | 6.1 cm / 0.7 g | 19.4 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 86.6 s | 0.2 cm | - | 5.4 cm / 179.8 g | 17.0 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r06 | WS02 | 7.33 m | 0 |
| r06 | WS09 | 14.13 m | 0 |
| r06 | WS03 | 8.06 m | 0 |
| r06 | WS02 | 3.7 m | 0 |
| r06 | WS03 | 3.97 m | 0 |
| r06 | WS01 | 1.97 m | 0 |
| r06 | WS02 | 2.66 m | 0 |
| r06 | WS06 | 7.28 m | 0 |
| r06 | WS04 | 5.75 m | 0 |
| r06 | FINISH | 7.88 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r06 | 21 | 5 | 2 | 1 | 6 | 2 | 2 |
