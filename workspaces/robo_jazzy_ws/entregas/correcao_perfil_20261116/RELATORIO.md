# Correção do perfil após integração da parede virtual — 16/11/2026

## Diagnóstico do novo bag

Fonte: `~/bags/giro_abertura_16-11_20261116_100316_118547/bag/bag_0.mcap`,
leitura offline sem publicar mensagens. O estado real anterior foi consultado:
`nav2_principal=true`, `supervisor_modo=observar` (`perfil_antes.json`).

Foram encontrados 37 registros de `observacao: passagem confirmada; sem transferencia`,
distribuídos em cinco identificadores de goal. Não houve transição para
`TRANSFERENCIA`. Não são 37 tentativas independentes de passagem: o supervisor
pode registrar repetidamente a mesma observação durante um goal.

O código em `alinhador_passagem.py`, método `_executar_principal`, confirma a
causalidade do comportamento: depois de validar a passagem por mapa e LiDAR,
`modo == observar` registra a observação e retorna `False` ao vigia. O Nav2
continua no controle; a rotina de travessia do alinhador não recebe a transferência.
Isso é diferente de a geometria da entrada ter sido recusada.

O bag também contém nove registros de falha do Nav2: dois com código 105
(`FAILED_TO_MAKE_PROGRESS`, conforme `nav2_msgs/FollowPath.action` instalado)
e sete com código 208 (`NO_VALID_PATH`, conforme `nav2_msgs/ComputePathToPose.action`).
Essas falhas não demonstram por si só que o alinhador teria concluído a travessia.
Há ainda 1456 avisos de scan antigo no período em que os sensores pararam,
antes da recuperação da comunicação USB. São problemas distintos da ausência de
transferência em modo observar.

## Causa da troca de perfil

A integração de fita usou o lançador `11-ativar-fita-nav2.sh`, que força o perfil
principal/observar. O sistema anterior desta sessão usava o perfil operacional
legado (`nav2_principal=false`). A escolha desse lançador alterou também o papel
do alinhador, além de carregar os filtros de câmera. Essa mudança não era
necessária para adicionar KeepoutFilter: a função `add_tape_filters` funciona
sobre o YAML operacional original.

## Correção aplicada

- Reiniciado somente o Nav2, com `nav2_principal=false`, parâmetros operacionais
  originais e BT `navigate_to_pose_smooth.xml`.
- Mantidos câmera métrica, `tape_keepout`, SLAM mapping, hardware, LiDAR,
  localização e ferramenta de goals do RViz em `/goal_pose_alinhado`.
- Adicionados somente `tape_keepout_filter` e `tape_inflation` aos dois costmaps,
  numa cópia do YAML original. O script verifica igualdade dos outros blocos e
  de cada chave não afetada dos costmaps, além de resolver o overlay operacional,
  conferir DWB e carregar a BT como XML válido.
- Mantido `giro_abertura=true` no destravar. A correção não substitui esse recurso
  por giro obrigatório nem altera margens/footprint/Collision Monitor.
- O lançador desta sessão e o gerador temporário de reabertura foram corrigidos
  para não reintroduzir o perfil principal quando a intenção for ligar a fita.
  Cópias anteriores foram preservadas neste diretório.
- Nenhum goal ou comando de movimento foi enviado durante a correção.

`subida_legado.log` contém a nova subida. `perfil_depois.json` registra os parâmetros
reais, lifecycle, ausência do árbitro principal e publicador final de `/cmd_vel`.
O parâmetro `supervisor_modo` continua existindo no código, mas o fluxo principal
não é selecionado quando `nav2_principal=false`. Não foi habilitado `aplicar`.

## Limites

A restauração permite novamente o fluxo operacional do alinhador; não comprova
sucesso físico da entrada. As falhas de planejamento/progresso e as correções de
localização observadas anteriormente continuam exigindo análise do próximo ensaio.
Não foi reduzida proteção para forçar a passagem.

Para abrir este perfil após encerrar uma instância anterior do Nav2:

```bash
bash ~/robo_jazzy_ws/entregas/correcao_perfil_20261116/nav2_legado_com_fita.sh
```

O lançador pressupõe que câmera/keepout e base já estejam rodando; verifica dados
recentes e ausência de outra navegação antes de iniciar. Ele não inicia motores
por conta própria nem envia goals.
