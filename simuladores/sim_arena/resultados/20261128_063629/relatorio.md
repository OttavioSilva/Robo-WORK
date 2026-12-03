# Simulacao da arena manual - 28/11/2026 06:41

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| btt2_1 | PROBLEMA | 244.5 s | WS10 | SEM RESPOSTA (timeout 240 s) | 244.5 s | 6.2 cm | 11.2 cm | 26.2 cm / 2.7 g | 42.1 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| btt2_1 | WS10 | 13.02 m | 2 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| btt2_1 | 29 | 4 | 2 | 1 | 3 | 0 | 0 |
