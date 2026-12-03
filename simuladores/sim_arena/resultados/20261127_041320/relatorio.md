# Simulacao da arena manual - 27/11/2026 04:29

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r08 | PROBLEMA | 930.1 s | WS05 | WS05 SUCESSO folga=10.8cm ang=+2.7 centro=-1.6cm | 95.9 s | 3.7 cm | - | 3.1 cm / 2.6 g | 32.2 cm |
| | | | WS03 | WS03 SUCESSO folga=10.7cm ang=+1.4 centro=+1.0cm | 66.3 s | 7.1 cm | - | 6.0 cm / 1.2 g | 16.6 cm |
| | | | WS08 | WS08 SUCESSO folga=10.5cm ang=+0.2 centro=-0.8cm | 83.0 s | 7.8 cm | - | 3.7 cm / 0.1 g | 15.7 cm |
| | | | WS04 | WS04 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 175.9 s | 3.8 cm | - | 167.5 cm / 163.7 g | 64.9 cm |
| | | | WS06 | WS06 FALHOU encosto: nao consegui alinhar com a mesa (3.1 gr | 109.7 s | 5.3 cm | - | 14.3 cm / 3.0 g | 64.1 cm |
| | | | WS02 | WS02 SUCESSO folga=9.9cm ang=+1.6 centro=+2.2cm | 93.2 s | 0.3 cm | - | 2.5 cm / 1.6 g | 20.1 cm |
| | | | WS03 | WS03 SUCESSO folga=10.0cm ang=+1.2 centro=+3.9cm | 62.0 s | 6.0 cm | - | 3.3 cm / 1.0 g | 12.9 cm |
| | | | WS07 | WS07 SUCESSO folga=10.6cm ang=-0.2 centro=+1.1cm | 85.5 s | 0.1 cm | - | 3.0 cm / 0.2 g | 12.5 cm |
| | | | WS01 | WS01 SUCESSO folga=10.0cm ang=+1.1 centro=+2.3cm | 89.8 s | 8.4 cm | - | 2.1 cm / 1.0 g | 17.1 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 68.9 s | 6.9 cm | - | 7.1 cm / 179.9 g | 16.8 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r08 | WS05 | 4.63 m | 0 |
| r08 | WS03 | 3.04 m | 0 |
| r08 | WS08 | 8.05 m | 0 |
| r08 | WS04 | 7.39 m | 0 |
| r08 | WS06 | 4.45 m | 0 |
| r08 | WS02 | 7.54 m | 0 |
| r08 | WS03 | 3.93 m | 0 |
| r08 | WS07 | 6.68 m | 0 |
| r08 | WS01 | 6.5 m | 0 |
| r08 | FINISH | 5.26 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r08 | 37 | 0 | 2 | 9 | 6 | 8 | 15 |
