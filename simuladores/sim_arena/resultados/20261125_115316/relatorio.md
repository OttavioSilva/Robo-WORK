# Simulacao da arena manual - 25/11/2026 12:02

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| z_missao | PROBLEMA | 127.3 s | MESA2 | MESA2 FALHOU nao chegou na pose de aproximacao (navegacao, p | 50.0 s | 1.0 cm | - | 182.3 cm / 90.0 g | - |
| | | | SHELF | SHELF FALHOU nao chegou na pose de aproximacao (navegacao, p | 32.9 s | 1.0 cm | - | 243.5 cm / 45.0 g | - |
| | | | MESA1 | MESA1 FALHOU nao chegou na pose de aproximacao (navegacao, p | 33.7 s | 1.0 cm | - | 280.7 cm / 90.0 g | - |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 10.6 s | 1.0 cm | - | 11.3 cm / 90.0 g | - |
| z_shelf_fin | PROBLEMA | 172.0 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 172.0 s | 2.8 cm | - | 88.6 cm / 173.6 g | 19.6 cm |
| z_mesa1_fin | PROBLEMA | 169.0 s | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 169.0 s | 2.7 cm | - | 96.2 cm / 173.5 g | 9.7 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| z_missao | MESA2 | 0.0 m | 0 |
| z_missao | SHELF | 0.0 m | 0 |
| z_missao | MESA1 | 0.0 m | 0 |
| z_missao | FINISH | 0.0 m | 0 |
| z_shelf_fin | FINISH | 2.15 m | 0 |
| z_mesa1_fin | FINISH | 2.14 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| z_missao | 116 | 0 | 2 | 31 | 0 | 24 | 24 |
| z_shelf_fin | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| z_mesa1_fin | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
