# Simulacao da arena manual - 25/11/2026 08:51

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| s01_oeste_sul | PROBLEMA | 242.5 s | WS01 | SEM RESPOSTA (timeout 240 s) | 242.5 s | 10.0 cm | - | 82.9 cm / 91.4 g | 48.9 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| s01_oeste_sul | WS01 | 6.07 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| s01_oeste_sul | 16 | 4 | 2 | 0 | 0 | 0 | 0 |
