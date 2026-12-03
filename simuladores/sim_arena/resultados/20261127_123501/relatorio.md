# Simulacao da arena manual - 27/11/2026 12:40

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| h01_missao_1125 | OK | 318.8 s | WS10 | WS10 SUCESSO folga=9.3cm ang=+0.3 centro=-3.7cm | 72.3 s | 3.3 cm | - | 2.3 cm / 0.4 g | 10.9 cm |
| | | | WS09 | WS09 SUCESSO folga=10.3cm ang=+1.1 centro=+2.9cm | 112.3 s | 2.5 cm | - | 2.7 cm / 0.9 g | 28.0 cm |
| | | | WS06 | WS06 SUCESSO folga=10.5cm ang=+0.5 centro=-1.8cm | 73.5 s | 8.5 cm | - | 3.8 cm / 0.5 g | 28.7 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 60.8 s | 9.2 cm | - | 8.8 cm / 179.5 g | 17.6 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| h01_missao_1125 | WS10 | 5.62 m | 0 |
| h01_missao_1125 | WS09 | 4.05 m | 0 |
| h01_missao_1125 | WS06 | 4.47 m | 0 |
| h01_missao_1125 | FINISH | 4.63 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| h01_missao_1125 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
