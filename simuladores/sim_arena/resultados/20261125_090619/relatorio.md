# Simulacao da arena manual - 25/11/2026 09:24

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| f_ws07 | OK | 89.6 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 89.6 s | 6.5 cm | - | 17.5 cm / 175.1 g | 47.8 cm |
| f_sh03 | OK | 51.2 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 51.2 s | 7.5 cm | - | 9.2 cm / 176.9 g | 7.7 cm |
| f_ws09 | PROBLEMA | 111.6 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 111.6 s | 0.0 cm | - | 286.7 cm / 153.1 g | 28.3 cm |
| f_norte_aberto | OK | 80.6 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 80.6 s | 4.8 cm | - | 20.0 cm / 175.0 g | 23.3 cm |
| f_pp02 | OK | 51.7 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 51.7 s | 0.8 cm | - | 18.3 cm / 175.1 g | 18.8 cm |
| f_pp01 | PROBLEMA | 83.2 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 83.2 s | 0.0 cm | - | 21.1 cm / 176.6 g | 28.7 cm |
| f_sh02 | PROBLEMA | 166.0 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 166.0 s | 0.4 cm | - | 8.3 cm / 177.3 g | 45.2 cm |
| f_ws04 | PROBLEMA | 243.0 s | FINISH | SEM RESPOSTA (timeout 240 s) | 243.0 s | 6.3 cm | - | 140.0 cm / 94.8 g | 49.3 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| f_ws07 | FINISH | 4.39 m | 0 |
| f_sh03 | FINISH | 4.62 m | 0 |
| f_ws09 | FINISH | 4.54 m | 0 |
| f_norte_aberto | FINISH | 6.78 m | 0 |
| f_pp02 | FINISH | 5.75 m | 0 |
| f_pp01 | FINISH | 7.0 m | 0 |
| f_sh02 | FINISH | 9.83 m | 0 |
| f_ws04 | FINISH | 7.32 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| f_ws07 | 8 | 2 | 2 | 0 | 0 | 0 | 0 |
| f_sh03 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| f_ws09 | 26 | 2 | 2 | 1 | 0 | 0 | 0 |
| f_norte_aberto | 8 | 2 | 2 | 0 | 0 | 0 | 0 |
| f_pp02 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| f_pp01 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| f_sh02 | 18 | 2 | 2 | 0 | 0 | 0 | 0 |
| f_ws04 | 38 | 3 | 2 | 1 | 0 | 1 | 2 |
