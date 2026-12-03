# Simulacao da arena manual - 25/11/2026 02:23

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s01_oeste_sul | OK | 242.9 s | WS01 | WS01 SUCESSO folga=10.8cm ang=-0.3 centro=+0.3cm | 96.9 s | 6.0 cm | - | 1.8 cm / 0.4 g | 73.8 cm |
| | | | WS02 | WS02 SUCESSO folga=10.1cm ang=+0.6 centro=+1.5cm | 44.5 s | 6.5 cm | - | 2.0 cm / 0.6 g | 20.5 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 101.5 s | 7.5 cm | - | 8.5 cm / 124.3 g | 26.8 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| s01_oeste_sul | WS01 | 5.24 m | 0 |
| s01_oeste_sul | WS02 | 2.21 m | 0 |
| s01_oeste_sul | FINISH | 6.86 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| s01_oeste_sul | 35 | 4 | 2 | 0 | 0 | 0 | 0 |
