# Simulacao da arena manual - 27/11/2026 04:45

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r09 | PROBLEMA | 912.8 s | WS01 | WS01 SUCESSO folga=8.6cm ang=+0.5 centro=+3.8cm | 66.5 s | 7.2 cm | - | 4.3 cm / 0.5 g | 16.5 cm |
| | | | WS03 | WS03 SUCESSO folga=10.7cm ang=+2.6 centro=+2.5cm | 46.4 s | 7.2 cm | - | 5.0 cm / 2.4 g | 14.9 cm |
| | | | WS04 | WS04 SUCESSO folga=10.4cm ang=+2.7 centro=-2.8cm | 97.8 s | 0.3 cm | - | 5.1 cm / 2.9 g | 25.5 cm |
| | | | WS01 | WS01 SUCESSO folga=10.7cm ang=+1.9 centro=-2.6cm | 83.9 s | 1.7 cm | - | 2.9 cm / 1.9 g | 18.6 cm |
| | | | WS10 | WS10 SUCESSO folga=10.5cm ang=-0.2 centro=-3.3cm | 89.2 s | 3.0 cm | - | 3.0 cm / 0.0 g | 17.1 cm |
| | | | WS04 | WS04 FALHOU encosto: nao consegui alinhar com a mesa (3.2 gr | 151.2 s | 5.8 cm | - | 14.1 cm / 3.3 g | 29.4 cm |
| | | | WS02 | WS02 SUCESSO folga=10.8cm ang=+0.6 centro=+1.0cm | 105.5 s | 7.0 cm | - | 3.0 cm / 0.4 g | 23.1 cm |
| | | | WS06 | WS06 SUCESSO folga=10.4cm ang=+0.2 centro=+1.9cm | 144.4 s | 3.0 cm | - | 2.8 cm / 0.1 g | 29.4 cm |
| | | | WS08 | WS08 SUCESSO folga=8.7cm ang=-0.3 centro=-3.0cm | 72.7 s | 7.5 cm | - | 3.8 cm / 0.4 g | 22.8 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 55.3 s | 7.5 cm | - | 6.0 cm / 176.5 g | 18.4 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r09 | WS01 | 5.24 m | 0 |
| r09 | WS03 | 2.19 m | 0 |
| r09 | WS04 | 3.8 m | 0 |
| r09 | WS01 | 5.26 m | 0 |
| r09 | WS10 | 6.64 m | 0 |
| r09 | WS04 | 9.05 m | 0 |
| r09 | WS02 | 6.1 m | 0 |
| r09 | WS06 | 7.28 m | 0 |
| r09 | WS08 | 5.51 m | 0 |
| r09 | FINISH | 4.52 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r09 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
