# Alinhador no retorno — 16/11/2026

## Reprodução

No retorno do bag `alinhador_operacional_16-11_20261116_102111_620196`, o log
registrou uma passagem em (1,84; 0,86), mas retornou `sem espaco livre para a pose
de preparo`. A reprodução usa o mapa do recorte de 10:32:15, início aproximado
(1,90; 2,51) e destino (0,14; 0,07). Não foram enviados goals ao robô.

O mesmo núcleo geométrico, antes da alteração, reproduziu a recusa. A passagem
foi detectada com eixo -87,18° e largura de mapa 0,675 m; também foi reconhecida
uma curva para o corredor seguinte. O problema acontecia antes da ativação da
travessia: todas as poses de preparo sobre o prolongamento do eixo eram recusadas,
inclusive nas tentativas existentes sem margem. Não era uma restrição de sentido
ida/volta nem atuação do supervisor.

O prolongamento do eixo coloca o preparo nominal em aproximadamente
(1,814; 1,455), intersectando a parede do mapa. A rota que já estava sendo
analisada passa cerca de 16 cm ao lado, oferecendo preparo livre em
(1,974; 1,487), com a mesma orientação -87,18° e distância longitudinal de 0,625 m
até a entrada. `preparo_retorno.png` compara as poses e o corpo com margem.

## Correção PREPARO_RETORNO_20261116

Em `alinhador_passagem.py`, a busca original sobre o eixo continua tendo
prioridade, preservando distâncias, margens e ordem existentes. Somente quando
ela falha, a função procura um ponto **na própria rota que já está analisando**,
antes da passagem, com:

- distância longitudinal nos limites já considerados, 0,45–1,00 m com o preparo
  padrão de 0,60 m;
- desvio lateral máximo de 0,20 m em relação ao eixo;
- tangente da rota a até 30° do sentido de entrada;
- footprint inteiro livre com margem de 3 cm e toda a pose em área conhecida.

O requisito de área conhecida foi adicionado como opção de `pose_livre`, usada
somente por essa nova alternativa. Chamadas anteriores mantêm a semântica anterior.
A busca alternativa não afina o footprint, não aceita pose ocupada e não reduz a
margem a zero. Também não cria uma rota substituta nem força movimento direto até
o preparo: a chegada continua passando pelo mecanismo existente do Nav2,
giro seguro, sensores, cancelamento e Collision Monitor.

A entrada, saída, eixo, largura e reconhecimento da curva permanecem os mesmos.
A travessia continua medida/controlada pelo LiDAR. A nova pose só torna possível
planejar o preparo; ainda pode ser recusada pelo Nav2/costmap ou pelos sensores
na execução. O log `PREPARO_RETORNO: preparo na rota existente...` identifica o uso
da alternativa no próximo ensaio.

## Validação e implantação

47 testes passaram, incluindo oito novos casos: reprodução do bag antes/depois,
ida do mesmo trecho igual ao comportamento anterior, ausência de passagem, mapa
ocupado/desconhecido, limite lateral, sentido incompatível e preservação da
semântica original de `pose_livre`. Também passaram as suítes existentes de
passagem bloqueada e coordenação principal; esta última é regressão de código,
não ativação desse perfil no robô.

O novo planejamento devolveu uma etapa de preparo válida e a informação da curva
no retorno que antes não produzia etapas. Isso é validação offline, não prova de
travessia física concluída.

Após cancelamento e conferência de parada, somente a navegação foi recarregada.
Mantidos `nav2_principal=false`, `giro_abertura=true`, horizonte DWB de 1,5 s,
inflação, proteções e base/percepção existentes. Não houve envio de goal nem
comando de velocidade na implantação. `estado_ativo.json` registra os parâmetros
reais e o lifecycle após a subida.

## Artefatos e retorno

- `reproducao.json` / `reproducao.log`: resultado antes/depois e candidatos;
- `mapa_retorno.npz`: recorte completo do mapa usado;
- `preparo_retorno.png`: comparação geométrica;
- `test_preparo_retorno.py`, `testes.log`: regressões e resultados;
- `mudancas.patch`: diferença isolada;
- `alinhador_passagem.py.antes`: backup anterior, preservando alterações preexistentes;
- `subida.log`, `estado_ativo.json`: implantação.

O script roda diretamente de `src`, sem necessidade de compilar C++. Para
reverter, restaurar o backup acima apenas se não houver alterações posteriores
que precisem ser preservadas, e recarregar a navegação; não altera processos vivos.
A correção não cobre automaticamente toda situação de retorno: por exemplo,
passagens ignoradas por já começarem muito perto do início do caminho continuam
seguindo a política anterior. O caso reproduzido ficava a 1,71 m do início e foi
recusado especificamente pelo preparo no eixo.
