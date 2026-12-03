# Simulacao da arena manual - 28/11/2026 01:35

Pilha atual (Nav2 + alinhador + destravar + filtro + AMCL no mapa manual), modelo do motor da bancada.
Folga = menor distancia do footprint real a parede/mesa (cena) ou obstaculo. Colisao = folga <= 0,5 cm.

| cenario | resultado | tempo | trecho | disse | tempo | folga cena | folga obst | erro final | erro AMCL max |
|---|---|---|---|---|---|---|---|---|---|
| d00_sem_obstaculo | OK | 70.2 s | WS10 | WS10 SUCESSO folga=10.7cm ang=-0.1 centro=-3.1cm | 70.2 s | 4.9 cm | - | 3.2 cm / 0.2 g | 13.0 cm |
| d01_poste_ws10 | PROBLEMA | 161.0 s | WS10 | WS10 FALHOU encosto: nao consegui alinhar com a mesa (3.2 gr | 161.0 s | 6.7 cm | 6.9 cm | 13.7 cm / 3.4 g | 29.5 cm |
| d02_poste_ws03 | OK | 73.7 s | WS03 | WS03 SUCESSO folga=10.1cm ang=+1.3 centro=+2.6cm | 73.7 s | 7.2 cm | 21.0 cm | 4.6 cm / 1.1 g | 12.3 cm |
| d03_poste_parcial_ws07 | OK | 70.6 s | WS07 | WS07 SUCESSO folga=7.0cm ang=+0.3 centro=-0.5cm | 70.6 s | 5.8 cm | 5.6 cm | 2.2 cm / 0.4 g | 14.6 cm |

| cenario | trecho | percurso | visitas obst (<0,5 m) |
|---|---|---|---|
| d00_sem_obstaculo | WS10 | 5.54 m | 0 |
| d01_poste_ws10 | WS10 | 7.46 m | 1 |
| d02_poste_ws03 | WS03 | 4.6 m | 2 |
| d03_poste_parcial_ws07 | WS07 | 5.49 m | 1 |

| cenario | destravar | anti-ciscado | recuperacoes | aborts no log | passagem imposs. | reinsistir | memoria barreira |
|---|---|---|---|---|---|---|---|
| d00_sem_obstaculo | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| d01_poste_ws10 | 7 | 2 | 2 | 0 | 0 | 0 | 0 |
| d02_poste_ws03 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
| d03_poste_parcial_ws07 | 0 | 0 | 2 | 0 | 0 | 0 | 0 |
