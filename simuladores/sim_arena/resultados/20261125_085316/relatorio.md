# Simulacao da arena manual - 25/11/2026 09:02

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| f_ws07 | OK | 94.7 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 94.7 s | 2.1 cm | - | 23.5 cm / 175.5 g | 61.3 cm |
| f_sh03 | OK | 51.0 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 51.0 s | 7.5 cm | - | 11.8 cm / 178.6 g | 12.0 cm |
| f_ws09 | PROBLEMA | 164.7 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 164.7 s | 0.0 cm | - | 6.6 cm / 178.0 g | 19.7 cm |
| f_norte_aberto | PROBLEMA | 69.6 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 69.6 s | 0.0 cm | - | 247.7 cm / 119.0 g | 22.4 cm |
| f_pp02 | PROBLEMA | 52.0 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 52.0 s | 0.0 cm | - | 18.4 cm / 175.6 g | 20.9 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| f_ws07 | FINISH | 4.85 m | 0 |
| f_sh03 | FINISH | 4.61 m | 0 |
| f_ws09 | FINISH | 7.46 m | 0 |
| f_norte_aberto | FINISH | 4.43 m | 0 |
| f_pp02 | FINISH | 5.81 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| f_ws07 | 8 | 2 | 2 | 0 | 0 | 0 | 0 |
| f_sh03 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| f_ws09 | 37 | 2 | 2 | 0 | 0 | 0 | 0 |
| f_norte_aberto | 16 | 2 | 2 | 1 | 0 | 0 | 0 |
| f_pp02 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
