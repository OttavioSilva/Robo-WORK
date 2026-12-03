# Simulacao da arena manual - 25/11/2026 09:31

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| f_ws09 | PROBLEMA | 81.7 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 81.7 s | 4.8 cm | - | 302.6 cm / 140.5 g | 21.7 cm |
| f_sh02 | OK | 1.2 s | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 1.2 s | 5.0 cm | - | 302.6 cm / 140.5 g | - |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| f_ws09 | FINISH | 3.49 m | 0 |
| f_sh02 | FINISH | 0.0 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| f_ws09 | 18 | 2 | 2 | 1 | 0 | 0 | 0 |
| f_sh02 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
