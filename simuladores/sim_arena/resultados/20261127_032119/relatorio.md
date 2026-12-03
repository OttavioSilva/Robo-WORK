# Simulacao da arena manual - 27/11/2026 03:41

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| r05 | OK | 1182.3 s | WS08 | WS08 SUCESSO folga=9.6cm ang=-0.2 centro=-1.6cm | 65.2 s | 8.5 cm | - | 1.1 cm / 0.2 g | 18.1 cm |
| | | | WS04 | WS04 SUCESSO folga=10.0cm ang=-0.6 centro=-3.3cm | 226.5 s | 2.8 cm | - | 4.2 cm / 0.5 g | 22.8 cm |
| | | | WS06 | WS06 SUCESSO folga=10.4cm ang=-0.1 centro=-0.4cm | 99.2 s | 7.5 cm | - | 2.5 cm / 0.1 g | 18.1 cm |
| | | | WS10 | WS10 SUCESSO folga=7.4cm ang=-2.2 centro=+1.1cm | 60.4 s | 4.0 cm | - | 1.8 cm / 2.2 g | 12.3 cm |
| | | | WS09 | WS09 SUCESSO folga=10.4cm ang=+1.1 centro=+2.6cm | 104.7 s | 5.1 cm | - | 2.5 cm / 1.1 g | 21.9 cm |
| | | | WS02 | WS02 SUCESSO folga=10.3cm ang=+1.3 centro=+5.2cm | 206.5 s | 5.8 cm | - | 4.1 cm / 1.3 g | 56.2 cm |
| | | | WS06 | WS06 SUCESSO folga=10.5cm ang=+1.2 centro=+0.9cm | 123.3 s | 2.2 cm | - | 2.9 cm / 1.3 g | 33.7 cm |
| | | | WS02 | WS02 SUCESSO folga=10.3cm ang=+1.6 centro=+2.9cm | 100.1 s | 8.3 cm | - | 3.0 cm / 1.6 g | 19.9 cm |
| | | | WS04 | WS04 SUCESSO folga=10.3cm ang=+0.9 centro=-2.4cm | 117.1 s | 1.3 cm | - | 5.5 cm / 1.0 g | 22.3 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 79.2 s | 3.8 cm | - | 4.2 cm / 179.6 g | 17.5 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| r05 | WS08 | 4.54 m | 0 |
| r05 | WS04 | 12.85 m | 0 |
| r05 | WS06 | 5.34 m | 0 |
| r05 | WS10 | 2.84 m | 0 |
| r05 | WS09 | 5.64 m | 0 |
| r05 | WS02 | 11.56 m | 0 |
| r05 | WS06 | 7.37 m | 0 |
| r05 | WS02 | 7.62 m | 0 |
| r05 | WS04 | 5.44 m | 0 |
| r05 | FINISH | 7.83 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| r05 | 42 | 12 | 2 | 1 | 6 | 3 | 3 |
