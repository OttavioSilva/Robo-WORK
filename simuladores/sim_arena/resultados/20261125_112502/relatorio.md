# Simulacao da arena manual - 25/11/2026 11:31

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| z_missao | PROBLEMA | 110.5 s | MESA2 | MESA2 FALHOU nao chegou na pose de aproximacao (navegacao, p | 40.2 s | 1.0 cm | - | 182.3 cm / 90.0 g | - |
| | | | SHELF | SHELF FALHOU nao chegou na pose de aproximacao (navegacao, p | 32.3 s | 1.0 cm | - | 243.5 cm / 45.0 g | - |
| | | | MESA1 | MESA1 FALHOU nao chegou na pose de aproximacao (navegacao, p | 32.7 s | 1.0 cm | - | 280.7 cm / 90.0 g | - |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 5.2 s | 1.0 cm | - | 0.0 cm / 0.0 g | - |
| z_shelf_fin | PROBLEMA | 107.9 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 107.9 s | 2.0 cm | - | 163.2 cm / 121.8 g | 19.8 cm |
| z_mesa1_fin | PROBLEMA | 85.8 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 85.8 s | 3.3 cm | - | 117.1 cm / 179.9 g | 11.6 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| z_missao | MESA2 | 0.0 m | 0 |
| z_missao | SHELF | 0.0 m | 0 |
| z_missao | MESA1 | 0.0 m | 0 |
| z_missao | FINISH | 0.0 m | 0 |
| z_shelf_fin | FINISH | 2.23 m | 0 |
| z_mesa1_fin | FINISH | 2.89 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| z_missao | 99 | 0 | 2 | 28 | 0 | 24 | 25 |
| z_shelf_fin | 34 | 4 | 2 | 1 | 0 | 0 | 0 |
| z_mesa1_fin | 8 | 0 | 2 | 0 | 0 | 0 | 0 |
