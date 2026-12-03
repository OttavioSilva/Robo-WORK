# Análise offline da falha — 17/11/2026

## Escopo e correção do diagnóstico anterior

O usuário retirou o USB às 10:30. O erro serial desse horário é esperado e não explica as falhas anteriores. Nenhum processo foi reiniciado nem foram enviados goals/velocidades nesta análise.

Fontes: log integral `~/logs/retomada_20261117_083840/5.log`; bag 08:56:24–09:06:23 (`curva_diag_20261117_085622`); captura 10:31:40–10:31:55 (`curva_diag_20261117_103139_888337`). Não existe bag do intervalo 09:42–09:45. As comparações de grids nos horários vizinhos não reproduzem a falha exata.

## Duas falhas distintas

1. 09:42:28 (timestamp 1794919348): travessia reta SUCESSO; começa saída lateral ESQUERDA. Surgem folgas traseiras de 2–4 cm, paradas e correções. Entre 09:43:23 e 09:43:52, o log alterna repetidamente “Paredes acabaram perto da saída” e “Rumo saiu ... corrigindo parado”, com erros de aproximadamente −5,1° a −7,2°. Às 09:43:53 a curva aborta por TEMPO MÁXIMO. Nesta tentativa, a causa terminal não foi “CM bloqueou quatro vezes”, como no dia anterior.
2. 09:44:34–09:45:10: NavFn falha repetidamente até (1,95;3,43), inclusive após limpezas e recuperações. Às 09:45:29, um pedido até (2,02;2,37), partindo da mesma posição registrada (1,90;1,09), obtém caminho e chega às 09:45:52. O problema de planejamento depende do destino/trecho adicional, e não equivale a incapacidade geral de andar.

O código `TravessiaLateral._deslizar_fundido` explica as interrupções de rumo: erro >5° inicia pulso de giro parado; `passo` limita o pulso, volta a assentar/medir e tenta deslizar. Os logs comprovam que o rumo volta a exceder o limite; não medem quanto cada pulso girou nem permitem separar giro ineficaz, deriva real, erro IMU ou referência. O método `_mudar` também reinicia o orçamento de correções quando há ≥6 cm de progresso entre paradas, portanto muitas correções no log não demonstram por si só que o limite foi ignorado. Não é justificável aumentar timeout/retentativas ou reduzir segurança com esses dados. `pulso_giro_adapta` já existe como opção experimental, mas esta análise não o ativou.

## LiDAR no intervalo gravado

08:56–09:06: ~6,09 Hz; 3.631 scans brutos e 3.631 nav; maior intervalo de carimbo 0,330 s, zero lacunas >0,5 s. Atraso mediano/nav 7,3 ms, percentil 99 12,9 ms. Fração finita bruta mediana 88,9%; frontal/nav 63,3%. Essa redução ocorre na cadeia de filtros e não pode ser chamada de perda elétrica do laser sem examinar os raios removidos. IMU ~25 Hz, maior intervalo 0.060 s.

Contadores incrementaram: 57.846 pacotes LiDAR bons; 146 checksums ruins; 9 quadros LiDAR ruins; 115 quadros USB RX ruins no diagnóstico do dispositivo; zero host_bad_crc_frames e zero host_invalid_frames. Erros existem, mas a taxa de entrega e os gaps registrados não comprovam defeito do LiDAR nem explicam automaticamente a falha 39 minutos depois. Três logs de descarte por TF apareceram no bag inicial; há outros no log durante os ensaios, exigindo correlação temporal antes de atribuir causa.

## Mapa e costmap

Análise de conectividade em 8 vizinhos, células costmap <253 e opção adicional unknown=255; tolerância de destino 10 cm. Não é replay exato NavFn nem teste de passagem do footprint.

Às 09:06, tanto o mapa quanto o costmap conectam (1,90;1,09) aos dois destinos. Custo do destino distante 126; próximo 0; início 98.

No snapshot de costmap 10:31, essas três coordenadas estão com custo 253 (inscribed), embora o mapa bruto mantenha conexão. Ele possui 4.644 células letais: 4.328 sobre ocupação do mapa e 311 sobre mapa livre (5 restantes sobre desconhecido/intermediário). Às 09:06 eram 4.012 letais, 79 sobre livre. O mapa também mudou durante mapping: 535 novas células ocupadas e 131 removidas, saldo +404. Isso pode incluir observações legítimas, mudanças de pose e marcas acumuladas; não prova ruído a apagar.

No snapshot posterior, o obstáculo letal mais próximo do destino distante está a 9,4 cm, em (2,024;3,487), sobre célula livre do mapa; do início, a 16,1 cm, também sobre livre. A inflação transforma regiões em custo proibitivo. Os dados mostram que obstáculos além da camada estática podem fechar a rota, mas não se sabe quais desses pontos estavam presentes às 09:45 nem se eram obstáculos físicos reais, memória do scan ou acumulação. Após retirar o USB não chegam novos scans para limpar marcas; interpretar o snapshot posterior com essa limitação.

Aviso KeepoutFilter sem máscara não demonstra que uma parede virtual bloqueou o caminho; não há máscara correspondente gravada. Não foi desabilitado o filtro para ocultar o aviso.

## Conclusão prática

É possível avançar na análise sem o robô conectado: há evidência de repetição de correções sem conclusão na saída lateral e de bloqueio no planejamento/costmap em um trecho além do destino curto. A hipótese “LiDAR defeituoso” permanece não comprovada. Um próximo ensaio útil deve medir resposta de yaw de cada pulso, deslocamento lateral, scans frontal/nav e pontos que marcam o costmap durante a falha, com registro cobrindo todo o teste. Nenhuma alteração de controle/filtro foi aplicada nesta análise.

Reprodução: `source /opt/ros/jazzy/setup.bash; python3 analisar.py`. Resultados numéricos e grids extraídos estão neste diretório. Os bags e logs originais foram apenas lidos.
