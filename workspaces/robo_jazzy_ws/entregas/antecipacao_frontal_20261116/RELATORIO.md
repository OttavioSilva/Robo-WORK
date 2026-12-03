# Bloqueio da passagem e antecipação frontal — 16/11/2026

## Fonte e diagnóstico

Bag: `~/bags/alinhador_operacional_16-11_20261116_102111_620196/bag/bag_0.mcap`.
Foram extraídos scans bruto/frontal/navegação, mapa, costmaps nativos, TF, plano e
logs em quatro recortes, incluindo 10:29:40 (falha da imagem) e 10:32:15.
Não houve publicação de mensagens do bag para o robô.

A máscara `/virtual_wall/keepout_mask` teve uma mensagem gravada, com **zero
células ocupadas**. O bag não mostrou atualização posterior da máscara. A câmera
não explica esse fechamento do costmap.

Às 10:29:27, o alinhador registrou `ROTA_MAPA_OBSTACULO`: 15 células de objeto do
momento a menos de 35 cm da rota do mapa, primeira em aproximadamente (2,27; 3,04).
O preparo da rotação ocorreu, mas o goal para (2,31; 1,75) falhou às 10:29:40.
O destravar registrou depois `planner ok, frente 102 cm` e devolveu ao Nav2 por
considerar livres 50 cm na direção do caminho. Portanto havia espaço frontal
imediato, mas isso não comprova uma rota completa transitável até o destino.

No recorte de 10:29:40, a posição aproximada era (2,133; 4,816). Uma análise
simplificada da conectividade do centro encontrou:

- mapa SLAM: início e destino conectados, após excluir centros a até 21,5 cm de
  células não livres;
- costmap global: início e destino desconectados quando se excluem custos >=253.

Esse cálculo não substitui checagem de todo o footprint nem prova passagem física.
Ele confirma a diferença entre a rota disponível no mapa salvo e a representação
atual usada pelo planner.

Na região x=1,7..2,8 / y=2,6..3,5 havia 34 células letais do costmap global sobre
células livres do mapa. Em comparação aproximada no tempo, 22 tinham retorno do
scan frontal a até 10 cm. Nenhuma foi demonstrada livre por três raios adjacentes
passando pelo menos 10 cm além da marca. As demais podem incluir marcas anteriores,
diferenças temporais e região encoberta por retornos mais próximos. Isso **não
permite classificar todas como obstáculos falsos** nem atribuir a origem a um
objeto físico específico. É necessário distinguir retorno atual, marca acumulada
e erro de registro da localização.

No recorte de 10:32:15 houve ainda `passagem ... sem espaco livre para a pose de
preparo`. Esse diagnóstico do planejamento do preparo não é equivalente a uma
recusa genérica do LiDAR. O supervisor não estava no comando: `nav2_principal=false`.

Artefatos: `comparacao_entrada.png`, `snapshots.json`, `marcas_passagem.json`,
`conectividade.json`, `mascara_resumo.json` e `rosout.jsonl`. As comparações usam
mensagens próximas e transformações próximas no tempo, sem interpolação completa.
Na figura, lilás representa custo suave, laranja custo 253 e preto custo letal 254.

## Ajuste para antecipação sem aumentar inflação

O DWB estava configurado com `FollowPath.sim_time=0.8`. A velocidade máxima frontal
é 0,20 m/s: a projeção de um comando constante nessa velocidade é 0,16 m.
Foi alterado **somente `FollowPath.sim_time` para 1.5 s**, equivalente a até 0,30 m
na mesma velocidade. Esse é o horizonte de avaliação das trajetórias do controle
local; não é um novo raio de inflação nem uma distância fixa para disparar o
alinhador/destravar. O horizonte também se aplica às trajetórias com giro/lateral.

Foram preservados inflação de 0,55 m, footprint, padding, polígonos do Collision
Monitor, velocidades, BT, parâmetros de preparo e perfil operacional legado.
Não foi reativado supervisor nem alterada regra de ocupação/limpeza para forçar
uma passagem. O aumento do horizonte pode antecipar a rejeição de uma trajetória
que vai colidir, mas não reabre um costmap global desconectado nem garante desvio
ou sucesso no trajeto da imagem.

A mudança é aplicada sobre a cópia YAML de sessão pelo
`patch_horizonte_dwb.py`. Foram validadas aplicação numa cópia, idempotência,
restauração do backup e igualdade de todas as demais chaves YAML. O lançador
operacional foi preservado em `nav2_legado_com_fita.sh.antes` antes de acrescentar
a chamada ao patch. A configuração de fonte/instalação original não foi modificada.

Somente o Nav2 foi recarregado, após cancelamento e verificação de parada por
odometria. Não houve envio de goal ou comando de velocidade. A base, o SLAM e o
processo de câmera/keepout foram preservados. `parametros_ativos.json` registra
os parâmetros reais após a recarga. Falta o ensaio físico comparativo.

## Retorno

Para desfazer de modo persistente: remover do lançador
`entregas/correcao_perfil_20261116/nav2_legado_com_fita.sh` somente a linha que chama
`patch_horizonte_dwb.py`, e recarregar esse lançador após encerrar a instância atual.
Ele regenerará a cópia de sessão a partir do YAML original, cujo horizonte é 0,8 s.
O patch também oferece `--arquivo <yaml> --desfazer` para restaurar a cópia via
backup; isso sozinho não remove a reaplicação pelo lançador nem muda processos vivos.
