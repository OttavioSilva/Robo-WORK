# Simulacao da arena manual - 25/11/2026 11:38

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| z_missao | PROBLEMA | 120.2 s | MESA2 | MESA2 FALHOU nao chegou na pose de aproximacao (navegacao, p | 43.6 s | 1.0 cm | - | 182.3 cm / 90.0 g | - |
| | | | SHELF | SHELF FALHOU nao chegou na pose de aproximacao (navegacao, p | 35.0 s | 1.0 cm | - | 243.5 cm / 45.0 g | - |
| | | | MESA1 | MESA1 FALHOU nao chegou na pose de aproximacao (navegacao, p | 36.2 s | 1.0 cm | - | 280.7 cm / 90.0 g | - |
| | | | FINISH | FINISH SUCESSO chegou (ponto sem mesa) | 5.4 s | 1.0 cm | - | 0.0 cm / 0.0 g | - |
| z_shelf_fin | PROBLEMA | 64.2 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 64.2 s | 0.2 cm | - | 108.3 cm / 177.6 g | 20.6 cm |
| z_mesa1_fin | PROBLEMA | 85.5 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 85.5 s | 3.1 cm | - | 115.0 cm / 178.0 g | 12.0 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| z_missao | MESA2 | 0.0 m | 0 |
| z_missao | SHELF | 0.0 m | 0 |
| z_missao | MESA1 | 0.0 m | 0 |
| z_missao | FINISH | 0.0 m | 0 |
| z_shelf_fin | FINISH | 2.45 m | 0 |
| z_mesa1_fin | FINISH | 3.47 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| z_missao | 101 | 0 | 2 | 29 | 0 | 24 | 25 |
| z_shelf_fin | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| z_mesa1_fin | 8 | 2 | 2 | 0 | 0 | 0 | 0 |
