# Simulacao da arena manual - 28/11/2026 08:49

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| btt2_2 | PROBLEMA | 245.6 s | WS07 | SEM RESPOSTA (timeout 240 s) | 245.6 s | 22.2 cm | 11.2 cm | 109.6 cm / 7.8 g | 29.8 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| btt2_2 | WS07 | 13.16 m | 1 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| btt2_2 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
