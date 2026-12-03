# Simulacao da arena manual - 25/11/2026 09:28

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| f_ws09 | OK | 103.7 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa, entrada transladando) | 103.7 s | 7.0 cm | - | 19.4 cm / 173.2 g | 33.2 cm |
| f_sh02 | PROBLEMA | 50.4 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 50.4 s | 0.0 cm | - | 280.9 cm / 105.0 g | 119.6 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| f_ws09 | FINISH | 6.89 m | 0 |
| f_sh02 | FINISH | 5.74 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| f_ws09 | 8 | 2 | 2 | 0 | 0 | 0 | 0 |
| f_sh02 | 9 | 0 | 2 | 1 | 0 | 0 | 0 |
