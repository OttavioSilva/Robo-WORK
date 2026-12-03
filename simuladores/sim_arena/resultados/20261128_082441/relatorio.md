# Simulacao da arena manual - 28/11/2026 08:44

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| att1 | OK | 1168.1 s | WS01 | WS01 SUCESSO folga=10.5cm ang=+1.2 centro=+2.1cm | 71.1 s | 8.9 cm | - | 3.2 cm / 1.0 g | 19.0 cm |
| | | | WS10 | WS10 SUCESSO folga=10.3cm ang=-0.2 centro=-1.4cm | 106.1 s | 7.3 cm | - | 2.0 cm / 0.1 g | 17.6 cm |
| | | | SH04 | SH04 SUCESSO folga=10.5cm ang=+0.4 centro=+1.0cm | 104.4 s | 8.5 cm | - | 3.5 cm / 0.4 g | 36.0 cm |
| | | | WS04 | WS04 SUCESSO folga=10.1cm ang=+1.2 centro=-0.4cm | 123.6 s | 5.7 cm | - | 5.9 cm / 1.3 g | 24.9 cm |
| | | | WS04 | WS04 SUCESSO folga=8.7cm ang=+1.3 centro=-3.7cm | 15.0 s | 6.9 cm | - | 3.8 cm / 1.5 g | 6.4 cm |
| | | | WS09 | WS09 SUCESSO folga=10.7cm ang=+1.1 centro=+1.5cm | 99.2 s | 6.3 cm | - | 2.2 cm / 0.8 g | 19.8 cm |
| | | | WS09 | WS09 SUCESSO folga=10.2cm ang=+1.2 centro=+3.0cm | 25.1 s | 7.7 cm | - | 2.9 cm / 1.1 g | 7.6 cm |
| | | | WS10 | WS10 SUCESSO folga=10.7cm ang=+1.3 centro=-3.2cm | 103.9 s | 3.5 cm | - | 2.7 cm / 1.5 g | 32.2 cm |
| | | | WS07 | WS07 SUCESSO folga=9.3cm ang=+1.7 centro=+1.7cm | 45.3 s | 7.3 cm | - | 1.8 cm / 1.7 g | 12.1 cm |
| | | | WS01 | WS01 SUCESSO folga=10.5cm ang=-1.0 centro=+3.3cm | 108.4 s | 7.3 cm | - | 2.8 cm / 1.0 g | 22.3 cm |
| | | | SH04 | SH04 SUCESSO folga=10.4cm ang=+0.7 centro=+0.9cm | 172.0 s | 8.9 cm | - | 3.0 cm / 0.5 g | 34.4 cm |
| | | | WS10 | WS10 SUCESSO folga=10.3cm ang=+1.2 centro=-2.8cm | 113.5 s | 4.3 cm | - | 1.9 cm / 1.3 g | 30.1 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 80.4 s | 7.3 cm | - | 8.5 cm / 177.9 g | 17.8 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| att1 | WS01 | 3.5 m | 0 |
| att1 | WS10 | 6.66 m | 0 |
| att1 | SH04 | 5.66 m | 0 |
| att1 | WS04 | 8.28 m | 0 |
| att1 | WS04 | 0.54 m | 0 |
| att1 | WS09 | 6.4 m | 0 |
| att1 | WS09 | 0.87 m | 0 |
| att1 | WS10 | 4.36 m | 0 |
| att1 | WS07 | 1.99 m | 0 |
| att1 | WS01 | 7.15 m | 0 |
| att1 | SH04 | 11.31 m | 0 |
| att1 | WS10 | 5.27 m | 0 |
| att1 | FINISH | 5.42 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| att1 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
