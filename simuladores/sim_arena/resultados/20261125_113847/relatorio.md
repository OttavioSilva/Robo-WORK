# Simulacao da arena manual - 25/11/2026 11:48

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| z_missao | PROBLEMA | 150.9 s | MESA2 | MESA2 FALHOU nao chegou na pose de aproximacao (navegacao, p | 40.6 s | 1.0 cm | - | 182.3 cm / 90.0 g | - |
| | | | SHELF | SHELF FALHOU nao chegou na pose de aproximacao (navegacao, p | 32.5 s | 1.0 cm | - | 243.5 cm / 45.0 g | - |
| | | | MESA1 | MESA1 FALHOU nao chegou na pose de aproximacao (navegacao, p | 33.1 s | 1.0 cm | - | 280.7 cm / 90.0 g | - |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 44.6 s | 1.0 cm | - | 11.3 cm / 90.0 g | - |
| z_shelf_fin | PROBLEMA | 139.4 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 139.4 s | 7.8 cm | - | 83.2 cm / 87.4 g | 15.1 cm |
| z_mesa1_fin | PROBLEMA | 242.0 s | FINISH | SEM RESPOSTA (timeout 240 s) | 242.0 s | 7.5 cm | - | 269.7 cm / 0.0 g | - |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| z_missao | MESA2 | 0.0 m | 0 |
| z_missao | SHELF | 0.0 m | 0 |
| z_missao | MESA1 | 0.0 m | 0 |
| z_missao | FINISH | 0.0 m | 0 |
| z_shelf_fin | FINISH | 2.26 m | 0 |
| z_mesa1_fin | FINISH | 0.0 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| z_missao | 122 | 0 | 2 | 37 | 0 | 32 | 32 |
| z_shelf_fin | 39 | 0 | 2 | 9 | 0 | 8 | 8 |
| z_mesa1_fin | 35 | 0 | 2 | 5 | 0 | 5 | 5 |
