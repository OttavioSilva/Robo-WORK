# Simulacao da arena manual - 28/11/2026 08:24

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| amt | OK | 259.2 s | PP02 | PP02 SUCESSO folga=10.8cm ang=-0.3 centro=-2.3cm | 117.4 s | 6.8 cm | - | 2.8 cm / 0.3 g | 39.4 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 141.7 s | 8.5 cm | - | 6.6 cm / 178.1 g | 32.8 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| amt | PP02 | 7.83 m | 0 |
| amt | FINISH | 7.8 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| amt | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
