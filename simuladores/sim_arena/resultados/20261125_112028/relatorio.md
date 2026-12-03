# Simulacao da arena manual - 25/11/2026 11:23

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| f_ws09 | PROBLEMA | 87.7 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 87.7 s | 0.0 cm | - | 508.4 cm / 52.9 g | 559.5 cm |
| f_pp02 | PROBLEMA | 18.3 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 18.3 s | 26.4 cm | - | 497.1 cm / 95.7 g | 290.8 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| f_ws09 | FINISH | 3.2 m | 0 |
| f_pp02 | FINISH | 0.12 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| f_ws09 | 8 | 0 | 2 | 2 | 0 | 0 | 0 |
| f_pp02 | 0 | 0 | 2 | 1 | 0 | 0 | 0 |
