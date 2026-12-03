# Simulacao da arena manual - 25/11/2026 01:50

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| b01_oeste_fechado | PROBLEMA | 244.6 s | WS05 | SEM RESPOSTA (timeout 240 s) | 244.6 s | 9.2 cm | 0.0 cm | 140.2 cm / 124.0 g | 609.6 cm |
| b02_leste_fechado | PROBLEMA | 174.8 s | PP01 | PP01 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 121.1 s | 1.1 cm | 61.6 cm | 219.8 cm / 74.8 g | 12.9 cm |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 53.8 s | 12.4 cm | 61.7 cm | 12.4 cm / 3.6 g | 10.5 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| b01_oeste_fechado | WS05 | 9.06 m | 3 |
| b02_leste_fechado | PP01 | 7.47 m | 0 |
| b02_leste_fechado | FINISH | 5.34 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| b01_oeste_fechado | 49 | 0 | 2 | 7 | 25 | 7 | 0 |
| b02_leste_fechado | 0 | 0 | 2 | 0 | 6 | 0 | 0 |
