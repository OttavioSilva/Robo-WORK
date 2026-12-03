# Teste de 16/11/2026: inflação, recuperações e integração da fita

Bag analisado: `~/bags/teste_16-11_20261116_091904_976525/bag/bag_0.mcap`.
Duração registrada: 1063,41 s (17 min 43 s), 757304 mensagens. Leitura offline,
sem replay de comandos no robô e sem alteração do bag. A análise usou o MCAP
encerrado; a compactação do gravador pode continuar em paralelo.

## Achados

- Seis registros `GOAL FINAL: FALHOU`; oito mensagens de recusa de giro por
  `caminho a menos de 45 graus: giro nao ajuda` (não são oito falhas independentes).
- O alinhador já fazia giros de orientação e, em alguns casos, translações para
  liberar quinas. O destravar já tinha `giro_orientar=true`. A lacuna encontrada é
  avaliar uma pequena mudança de orientação para abrir a continuação, inclusive
  no sentido contrário ao ângulo inicial do caminho, quando a translação falha.
- Os dois costmaps tinham inflação de 0,55 m. A região de custo suave não equivale
  a contato físico nem torna cada célula do halo letal. Reduzir o halo não corrige
  automaticamente um footprint que intersecta uma célula letal.
- Foram medidas 311 mudanças consecutivas de `map -> odom` acima de 10 cm ou 5°,
  máximo de 0,808 m em translação e 12,97° em orientação. São mudanças da transformação,
  não prova de deslocamento físico. Não foi determinada a causa primária dessas
  correções. Elas podem deslocar observações acumuladas e mudar a relação do mapa
  com o LiDAR; não demonstram que toda zona colorida seja um obstáculo falso.
- Nos oito recortes, 95,9–98,7% das células letais globais correspondiam a células
  positivas do mapa SLAM mais próximo. As demais incluem obstáculos dinâmicos,
  diferenças temporais e marcas acumuladas; não são automaticamente fantasmas.
- Na falha da imagem, aproximadamente 09:29:01, 66 das 67 células letais locais
  a até 1,5 m tinham retorno LiDAR a até 15 cm. Nenhuma passou o teste conservador
  de três raios enxergando pelo menos 10 cm além da marca e sem retorno a 15 cm.
  Portanto o recorte não comprova uma região local livre bloqueada só por fantasmas.
- Às 09:35:29, três células letais locais passaram esse teste; o alinhamento foi
  aproximado, usando grade/scan/odom próximos, sem interpolação de todos os stamps.
  Isso é indício para investigar, não prova de ausência física do obstáculo.
- `/bloqueio_virtual` teve 80 nuvens não vazias em 2139 mensagens. O destravar
  marcou faixas de 30 cm por 10 s às 09:27:55, 09:29:41, 09:32:22 e 09:35:04.
  Essa marca é uma decisão do controlador e participa do costmap local; é distinta
  da fita da câmera. A rotina já publica nuvem vazia e pede limpeza ao expirar.
- Comparação pelo mesmo stamp: a memória de ponto cego acrescentou retornos em
  178 de 6479 scans, máximo de 16 raios. Isso ocorreu entre 09:35:14 e 09:35:43,
  portanto não explica a falha da imagem às 09:29. Não foi desativada.

## Alteração GIRO_ABERTURA_20261116

`recuperacao_avancada.py` e `destravar_node.py` receberam a opção ROS
`giro_abertura`, desativada por padrão no código e ativada explicitamente neste
ensaio após recarga. A opção não altera a arquitetura de navegação.

Após falharem as translações existentes, o destravar avalia giros de ±10, ±20,
±30 e ±40 graus, respeitando `giro_max`. Exige planner com caminho atual,
Collision Monitor ativo, exclusividade, histórico sem giro já fracassado,
varredura do corpo livre com margem de 4,5 cm e cobertura mínima existente.
Exige ainda continuação observada de pelo menos 15 cm na MESMA direção do caminho
no mundo e melhora de pelo menos 4 cm em relação à orientação inicial. Escolhe
maior continuação e, no empate, menor giro. Mantém os demais movimentos e os
bloqueios do histórico.

A execução usa a action `smart_spin` e a cadeia de comandos existente. Ao terminar,
a IMU deve confirmar o giro e um scan novo deve comprovar a abertura/continuação.
Uma action que responda sucesso após apenas um giro parcial não basta. Não foi
enviado goal nem comando de velocidade pelo procedimento de implantação.

No recorte de 09:35:04, com plano publicado 0,10 s antes, o replay encontrou giro
+40°, contra uma direção inicial de caminho de -16,9°. A continuação estimada
passou de 2 para 16 cm, com 62,5% de cobertura da varredura. Isso demonstra uma
opção geométrica na foto; não comprova que a recuperação física concluirá a rota.
Nos recortes sem plano recente a análise não autorizou giro de abertura.

Validação: 13 testes novos passaram, incluindo foto do bag, rotação correta dos
referenciais, ausência de cobertura, CM/exclusividade, histórico, limites, espaço
já livre e verificação de sucesso/parcial na execução. A suíte existente de
recuperação passou com 38 testes (151,96 s). Uma primeira execução conjunta foi
interrompida por SIGTERM, sem conclusão; as duas execuções finais acima concluíram.
As validações são offline/simuladas; falta o ensaio físico dessa opção.

## Integração da parede virtual

Foi usado o lançador operacional existente `Robo-WORK/terminais/11-ativar-fita-nav2.sh`,
com calibração métrica validada 640x480, foco automático desligado e sem máscara
da garra conforme perfil existente. A base e o SLAM mapping foram preservados.
O perfil anterior desta manhã era legado; a integração existente usa
`nav2_principal=true`, supervisor `observar` e árbitro exclusivo. Essa troca foi
feita na reinicialização autorizada, sem transferência de goal anterior.

KeepoutFilter e inflação da fita foram confirmados nos dois costmaps e o Nav2
ficou ativo. RViz específico mostra `/virtual_wall/segments`. A integração não
significa que haja fita detectada em cada imagem. Reiniciar visão/keepout reinicia
a memória de paredes da sessão; fitas precisam ser observadas novamente.

## Arquivos e retorno

- `costmaps_lidar.png`: oito comparações locais.
- `rosout.jsonl`, `events.json`, `grades.json`, `static_vs_global.json`,
  `paired_scans.json`, `replay_giro.json`: medidas e decisões.
- `testes_abertura.log`, `testes_regressao.log`: resultados finais dos testes.
- `backup/`: cópia anterior dos dois scripts, preservando alterações preexistentes.
- `mudancas_giro.patch`: diferença isolada desta alteração.

Desativar somente o comportamento novo, sem reiniciar:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
ros2 param set /destravar giro_abertura false
```

A opção volta a `false` em uma subida comum. Para novo ensaio após reiniciar,
ativar explicitamente com `ros2 param set /destravar giro_abertura true`.

Não foram reduzidos footprint, inflação, polígonos do CM ou limiares de cobertura.
Não foi alterada a configuração do SLAM nem promovido o supervisor a `aplicar`.
As correções de localização e a origem de cada marca suspeita continuam sendo
pontos para investigação; esta alteração não resolve a instabilidade do mapa.

Estado final: `giro_abertura=true` confirmado pelo serviço de parâmetros; verificador persistente `ok=true`, principal/observar e árbitro exclusivo. Ambos os costmaps com `tape_keepout_filter` e `tape_inflation`. Na amostra final a percepção métrica era válida e a máscara tinha zero células ocupadas (nenhuma fita observada). Uma consulta inicial do verificador teve timeout de parâmetros; consultas diretas e repetição persistente confirmaram o estado. Não há evidência de velocidades publicadas pela implantação.
