# Simulacao da arena manual - 27/11/2026 02:47

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r02 | PROBLEMA | 1004.9 s | WS02 | WS02 SUCESSO folga=10.0cm ang=+1.2 centro=+5.4cm | 67.6 s | 8.2 cm | - | 4.5 cm / 1.3 g | 18.8 cm |
| | | | WS04 | WS04 SUCESSO folga=10.1cm ang=+2.4 centro=-2.7cm | 101.0 s | 5.9 cm | - | 4.7 cm / 2.6 g | 25.4 cm |
| | | | WS09 | WS09 SUCESSO folga=10.6cm ang=-0.1 centro=+1.5cm | 79.1 s | 4.9 cm | - | 2.1 cm / 0.2 g | 22.3 cm |
| | | | WS01 | WS01 SUCESSO folga=8.2cm ang=-2.4 centro=+2.4cm | 154.7 s | 3.8 cm | - | 2.9 cm / 2.4 g | 28.9 cm |
| | | | WS04 | WS04 FALHOU encosto: nao consegui alinhar com a mesa (3.3 gr | 118.8 s | 0.0 cm | - | 14.6 cm / 3.4 g | 23.9 cm |
| | | | WS05 | WS05 SUCESSO folga=10.5cm ang=+0.4 centro=+3.2cm | 85.4 s | 7.0 cm | - | 3.7 cm / 0.4 g | 20.1 cm |
| | | | WS01 | WS01 SUCESSO folga=10.6cm ang=+1.2 centro=+1.7cm | 68.7 s | 8.9 cm | - | 2.4 cm / 1.2 g | 19.4 cm |
| | | | WS09 | WS09 SUCESSO folga=8.8cm ang=-0.2 centro=+2.0cm | 119.4 s | 4.8 cm | - | 1.2 cm / 0.3 g | 19.4 cm |
| | | | WS03 | WS03 SUCESSO folga=10.5cm ang=-2.3 centro=+2.5cm | 155.9 s | 0.1 cm | - | 4.7 cm / 2.5 g | 27.8 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 54.4 s | 7.7 cm | - | 4.6 cm / 179.5 g | 12.3 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r02 | WS02 | 4.54 m | 0 |
| r02 | WS04 | 5.49 m | 0 |
| r02 | WS09 | 5.92 m | 0 |
| r02 | WS01 | 8.51 m | 0 |
| r02 | WS04 | 5.24 m | 0 |
| r02 | WS05 | 3.85 m | 0 |
| r02 | WS01 | 3.85 m | 0 |
| r02 | WS09 | 10.44 m | 0 |
| r02 | WS03 | 8.94 m | 0 |
| r02 | FINISH | 4.16 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r02 | 21 | 2 | 2 | 2 | 3 | 2 | 2 |
