# Simulacao da arena manual - 28/11/2026 07:07

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| btt2_2 | PROBLEMA | 687.2 s | WS07 | WS07 SUCESSO folga=10.3cm ang=+0.4 centro=-4.7cm | 198.1 s | 9.0 cm | 11.3 cm | 4.5 cm / 0.3 g | 37.7 cm |
| | | | WS01 | WS01 SUCESSO folga=10.2cm ang=+1.0 centro=+1.7cm | 244.1 s | 8.5 cm | 28.4 cm | 2.6 cm / 1.1 g | 41.6 cm |
| | | | WS10 | SEM RESPOSTA (timeout 240 s) | 245.0 s | 8.5 cm | 37.0 cm | 43.0 cm / 0.0 g | 68.6 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| btt2_2 | WS07 | 10.54 m | 2 |
| btt2_2 | WS01 | 12.25 m | 2 |
| btt2_2 | WS10 | 11.82 m | 1 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| btt2_2 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
