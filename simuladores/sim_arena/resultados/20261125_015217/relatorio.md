# Simulacao da arena manual - 25/11/2026 01:59

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| b01_oeste_fechado | PROBLEMA | 422.4 s | WS05 | WS05 SUCESSO folga=10.2cm ang=-0.2 centro=-0.1cm | 238.1 s | 1.1 cm | 0.0 cm | 2.1 cm / 0.3 g | 591.6 cm |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 184.3 s | 0.0 cm | 6.2 cm | 196.0 cm / 177.6 g | 41.9 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| b01_oeste_fechado | WS05 | 9.05 m | 3 |
| b01_oeste_fechado | FINISH | 6.27 m | 1 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| b01_oeste_fechado | 93 | 13 | 2 | 11 | 14 | 11 | 0 |
