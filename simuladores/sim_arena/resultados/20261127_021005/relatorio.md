# Simulacao da arena manual - 27/11/2026 02:30

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r01 | PROBLEMA | 1170.6 s | WS01 | WS01 SUCESSO folga=10.8cm ang=+1.4 centro=+3.0cm | 73.3 s | 9.0 cm | - | 2.8 cm / 1.3 g | 17.3 cm |
| | | | WS06 | WS06 SUCESSO folga=10.8cm ang=+0.2 centro=+3.3cm | 109.5 s | 0.0 cm | - | 4.3 cm / 0.3 g | 31.7 cm |
| | | | WS05 | WS05 FALHOU encosto: face ausente ou desatualizada | 82.8 s | 9.3 cm | - | 27.0 cm / 3.3 g | 45.9 cm |
| | | | WS10 | WS10 SUCESSO folga=10.8cm ang=-2.8 centro=-0.7cm | 101.9 s | 2.3 cm | - | 2.3 cm / 2.6 g | 22.6 cm |
| | | | WS03 | WS03 SUCESSO folga=10.9cm ang=-0.0 centro=+2.1cm | 148.5 s | 0.0 cm | - | 4.9 cm / 0.2 g | 36.9 cm |
| | | | WS04 | WS04 FALHOU encosto: nao consegui alinhar com a mesa (3.2 gr | 173.6 s | 0.0 cm | - | 9.1 cm / 3.2 g | 26.7 cm |
| | | | WS06 | WS06 SUCESSO folga=9.9cm ang=+1.0 centro=-3.2cm | 105.3 s | 7.3 cm | - | 3.9 cm / 1.0 g | 21.4 cm |
| | | | WS08 | WS08 SUCESSO folga=8.4cm ang=-0.3 centro=-3.0cm | 76.5 s | 7.1 cm | - | 3.7 cm / 0.3 g | 27.0 cm |
| | | | WS04 | WS04 SUCESSO folga=10.8cm ang=+1.9 centro=-3.9cm | 214.2 s | 5.8 cm | - | 4.9 cm / 2.0 g | 70.8 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 85.1 s | 7.7 cm | - | 7.7 cm / 176.8 g | 18.9 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r01 | WS01 | 5.45 m | 0 |
| r01 | WS06 | 5.39 m | 0 |
| r01 | WS05 | 3.64 m | 0 |
| r01 | WS10 | 5.31 m | 0 |
| r01 | WS03 | 7.36 m | 0 |
| r01 | WS04 | 7.13 m | 0 |
| r01 | WS06 | 5.78 m | 0 |
| r01 | WS08 | 5.63 m | 0 |
| r01 | WS04 | 13.11 m | 0 |
| r01 | FINISH | 7.85 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r01 | 35 | 12 | 2 | 0 | 3 | 2 | 2 |
