# Simulacao da arena manual - 25/11/2026 02:15

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| b01_oeste_fechado | PROBLEMA | 215.1 s | WS05 | WS05 FALHOU nao chegou na pose de aproximacao (navegacao, pr | 178.8 s | 0.0 cm | 8.2 cm | 233.4 cm / 65.5 g | 645.5 cm |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 36.3 s | 19.2 cm | 47.8 cm | 170.2 cm / 154.8 g | - |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| b01_oeste_fechado | WS05 | 3.66 m | 4 |
| b01_oeste_fechado | FINISH | 0.0 m | 1 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| b01_oeste_fechado | 81 | 0 | 5 | 18 | 0 | 16 | 30 |
