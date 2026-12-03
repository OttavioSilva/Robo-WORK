# Simulacao da arena manual - 25/11/2026 11:19

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| f_ws09 | PROBLEMA | 40.3 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 40.3 s | 9.2 cm | - | 425.9 cm / 89.9 g | 512.3 cm |
| f_pp02 | PROBLEMA | 71.0 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 71.0 s | 0.0 cm | - | 517.3 cm / 96.6 g | 642.0 cm |
| f_pp01 | PROBLEMA | 127.9 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 127.9 s | 7.5 cm | - | 341.8 cm / 92.7 g | 650.7 cm |
| f_sh02 | PROBLEMA | 9.7 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 9.7 s | 6.3 cm | - | 684.0 cm / 179.5 g | 300.6 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| f_ws09 | FINISH | 0.75 m | 0 |
| f_pp02 | FINISH | 0.61 m | 0 |
| f_pp01 | FINISH | 2.77 m | 0 |
| f_sh02 | FINISH | 0.07 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| f_ws09 | 20 | 0 | 6 | 2 | 0 | 1 | 3 |
| f_pp02 | 0 | 0 | 2 | 3 | 4 | 2 | 2 |
| f_pp01 | 51 | 0 | 8 | 7 | 2 | 5 | 7 |
| f_sh02 | 9 | 0 | 6 | 1 | 0 | 0 | 0 |
