# Simulacao da arena manual - 27/11/2026 13:13

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| h01_missao_1125 | PROBLEMA | 370.3 s | WS10 | WS10 SUCESSO folga=8.1cm ang=+0.9 centro=-0.8cm | 68.4 s | 6.3 cm | - | 0.3 cm / 1.0 g | 12.9 cm |
| | | | WS09 | WS09 SUCESSO folga=8.9cm ang=+1.3 centro=+3.0cm | 128.6 s | 6.6 cm | - | 2.0 cm / 1.2 g | 29.0 cm |
| | | | WS06 | WS06 FALHOU encosto: nao consegui alinhar com a mesa (3.2 gr | 108.7 s | 7.2 cm | - | 10.2 cm / 3.1 g | 47.4 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 64.6 s | 15.4 cm | - | 6.1 cm / 179.0 g | 15.5 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| h01_missao_1125 | WS10 | 5.43 m | 0 |
| h01_missao_1125 | WS09 | 5.72 m | 0 |
| h01_missao_1125 | WS06 | 3.69 m | 0 |
| h01_missao_1125 | FINISH | 4.87 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| h01_missao_1125 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
