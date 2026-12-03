# Pontos inflados, curva e reposicionamento manual — 16/11/2026

O usuário informou ter levado o robô manualmente ao START, na direção original.
Antes do reset, a pose estimada era (1,863; 0,024), yaw -85°. Essa observação invalida
usar a divergência entre scan atual e mapa, nesse intervalo, como prova de retorno
falso: a odometria baseada em comandos não acompanhou o deslocamento manual.

Foram cancelados os pedidos pendentes, zerada a odometria, recarregado
`arena_11-11_1938` no START salvo (0,018; -0,007; 0,043 rad), apagada a memória de
paredes de fita e limpos os dois costmaps. Nenhum goal ou velocidade foi enviado.
As mesas salvas e o START original não foram regravados.

Após observar scans novos, o SLAM refinou a pose para aproximadamente
(-0,018; 0,266), yaw -2,82°. Uma comparação aproximada contra o PGM salvo, com
120 retornos a até 4 m, encontrou 90% a até 10 cm de célula ocupada na pose estimada,
contra 37,5% no START nominal. A mediana da distância aos obstáculos mapeados foi
3,2 cm contra 16 cm. Isso mostra melhor concordância do scan com a pose refinada;
não identifica por si só a causa física da diferença de referência. Não foi
forçado um TF/zero artificial para esconder esse desvio.

Na captura anterior ao reset, 4518 das 4848 células letais globais coincidiam
com o mapa estático; 330 estavam sobre células livres dele. O mapa continha 306
componentes de uma ou duas células (374 células). Essas componentes podem incluir
ruído e obstáculos finos reais; não foram apagadas sem evidência. A máscara de
fita estava vazia. Limpar costmaps não apaga ocupação da camada estática.

O diagnóstico de hardware confirmou a ponte reconectada com LiDAR sem alimentação
(0 RPM/0 pacotes), enquanto a IMU respondia. Depois de o usuário ligar o LiDAR,
voltaram scans recentes e IMU recente. O intervalo sem dados não foi mascarado
alterando timestamps ou timeout do Collision Monitor.

A falha relatada na passagem foi localizada no log de 11:13: a travessia reta
registrou SUCESSO, e a CURVA 1 lateral abortou após quatro bloqueios do Collision
Monitor. Houve medições de folga traseira de 2 cm, duas correções de 5 cm e novas
paradas para medir. Espaço no lado de saída não prova que a varredura inteira,
frente e traseira estavam livres. Não foram ampliadas retentativas nem reduzidos
polígonos. O último bag completo terminou às 10:33; não contém os scans desse
abortamento. `curva_1113.log` preserva as evidências textuais.

Foi iniciada uma gravação diagnóstica limitada a três minutos, de sensores,
TF/costmaps/comandos/diagnósticos, sem imagens e sem movimento automático. Seu
caminho está em `bag_diagnostico.txt`. Ela pode conter o reposicionamento manual
e o reset; interpretar os intervalos conforme `reposicionamento_manual.json`.
Ainda falta reproduzir a curva com scan/CM gravados e pose conferida para indicar
quais pontos exatos dispararam a proteção e validar eventual correção de controle.
