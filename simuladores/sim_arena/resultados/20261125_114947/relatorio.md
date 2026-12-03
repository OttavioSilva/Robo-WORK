# Simulacao da arena manual - 25/11/2026 11:53

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| z_missao | PROBLEMA | 165.3 s | MESA2 | MESA2 FALHOU nao chegou na pose de aproximacao (navegacao, p | 48.3 s | 1.0 cm | - | 182.3 cm / 90.0 g | - |
| | | | SHELF | SHELF FALHOU nao chegou na pose de aproximacao (navegacao, p | 34.8 s | 1.0 cm | - | 243.5 cm / 45.0 g | - |
| | | | MESA1 | MESA1 FALHOU nao chegou na pose de aproximacao (navegacao, p | 35.8 s | 1.0 cm | - | 280.7 cm / 90.0 g | - |
| | | | FINISH | FINISH FALHOU nao chegou na pose de aproximacao (navegacao,  | 46.4 s | 1.0 cm | - | 11.3 cm / 90.0 g | - |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| z_missao | MESA2 | 0.0 m | 0 |
| z_missao | SHELF | 0.0 m | 0 |
| z_missao | MESA1 | 0.0 m | 0 |
| z_missao | FINISH | 0.0 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| z_missao | 130 | 0 | 2 | 38 | 0 | 32 | 32 |
