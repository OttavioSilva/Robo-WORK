# Simulacao da arena manual - 26/11/2026 22:33

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| t02_oeste_centro | OK | 591.7 s | WS01 | WS01 SUCESSO folga=9.1cm ang=-0.2 centro=+3.3cm | 61.3 s | 8.0 cm | - | 2.5 cm / 0.1 g | 19.0 cm |
| | | | WS05 | WS05 SUCESSO folga=10.6cm ang=+0.8 centro=-1.1cm | 88.6 s | 2.7 cm | - | 2.7 cm / 0.8 g | 17.6 cm |
| | | | WS01 | WS01 SUCESSO folga=9.1cm ang=+0.8 centro=+2.8cm | 108.2 s | 7.6 cm | - | 2.4 cm / 0.9 g | 22.7 cm |
| | | | WS06 | WS06 SUCESSO folga=10.2cm ang=+1.5 centro=+3.0cm | 111.7 s | 7.5 cm | - | 2.0 cm / 1.4 g | 37.8 cm |
| | | | WS05 | WS05 SUCESSO folga=10.6cm ang=+0.9 centro=-1.6cm | 95.4 s | 5.1 cm | - | 2.7 cm / 0.9 g | 37.3 cm |
| | | | WS01 | WS01 SUCESSO folga=9.8cm ang=+0.4 centro=nd | 78.2 s | 8.6 cm | - | 2.4 cm / 0.3 g | 20.6 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 48.2 s | 8.6 cm | - | 6.5 cm / 175.0 g | 14.7 cm |
| t03_norte_sul | PROBLEMA | 771.4 s | WS07 | WS07 SUCESSO folga=8.8cm ang=+0.8 centro=-1.3cm | 75.8 s | 7.4 cm | - | 0.5 cm / 0.7 g | 12.8 cm |
| | | | WS03 | WS03 SUCESSO folga=10.4cm ang=+0.9 centro=+0.4cm | 92.9 s | 2.5 cm | - | 6.2 cm / 0.7 g | 22.8 cm |
| | | | WS07 | WS07 FALHOU encosto: face ausente ou desatualizada | 158.7 s | 5.1 cm | - | 1.3 cm / 0.4 g | 35.4 cm |
| | | | WS03 | WS03 SUCESSO folga=10.0cm ang=+1.1 centro=-0.2cm | 98.6 s | 6.1 cm | - | 7.5 cm / 0.9 g | 23.9 cm |
| | | | WS05 | WS05 SUCESSO folga=10.0cm ang=+0.8 centro=-1.4cm | 149.6 s | 3.8 cm | - | 2.5 cm / 0.8 g | 24.9 cm |
| | | | WS07 | WS07 SUCESSO folga=9.7cm ang=+0.1 centro=+2.9cm | 118.9 s | 8.2 cm | - | 2.5 cm / 0.1 g | 58.4 cm |
| | | | FINISH | FINISH SUCESSO chegou (ROTA_RETAS) | 77.0 s | 8.6 cm | - | 13.2 cm / 179.5 g | 22.3 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| t02_oeste_centro | WS01 | 2.8 m | 0 |
| t02_oeste_centro | WS05 | 3.16 m | 0 |
| t02_oeste_centro | WS01 | 3.92 m | 0 |
| t02_oeste_centro | WS06 | 5.17 m | 0 |
| t02_oeste_centro | WS05 | 3.91 m | 0 |
| t02_oeste_centro | WS01 | 3.79 m | 0 |
| t02_oeste_centro | FINISH | 2.7 m | 0 |
| t03_norte_sul | WS07 | 5.31 m | 0 |
| t03_norte_sul | WS03 | 6.29 m | 0 |
| t03_norte_sul | WS07 | 6.69 m | 0 |
| t03_norte_sul | WS03 | 6.34 m | 0 |
| t03_norte_sul | WS05 | 4.49 m | 0 |
| t03_norte_sul | WS07 | 5.74 m | 0 |
| t03_norte_sul | FINISH | 5.14 m | 0 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| t02_oeste_centro | 14 | 2 | 2 | 2 | 0 | 2 | 2 |
| t03_norte_sul | 21 | 4 | 2 | 3 | 0 | 3 | 3 |
