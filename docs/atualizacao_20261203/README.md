# Captura do notebook do robô em 3 de dezembro de 2026

Esta captura consolida o workspace Jazzy, a navegação, a garra, o painel, a calibração da câmera, as missões, os mapas operacionais e os simuladores. Inclui a atualização Delta-2D/M2M2 de 26/11 e o diagnóstico da semana de 23 a 28/11.

Os caminhos no [inventário](inventario.tsv.gz) são relativos à pasta pessoal do notebook. Para procurar um arquivo, use `zcat inventario.tsv.gz | less -S`. Quando há correspondência por conteúdo, a coluna final indica o caminho no GitHub, inclusive para arquivos dentro de pacotes. Os registros compactados podem ser listados com `tar -tzf nome-do-pacote.tar.gz`.

Os arquivos com extensão .tar.xz contêm mapas e complementos de operação. Para os pacotes fracionados, reúna as partes em ordem numérica. Por exemplo, na pasta dos registros, use `cat mapas.tar.xz.part-* | tar -tJf -` para listar os mapas contidos. Os nomes internos reproduzem os caminhos do notebook.

| Situação no momento da publicação | Arquivos locais |
|---|---:|
| Arquivo no repositório | 3090 |
| Conteúdo nos pacotes de mapas e operação | 135 |
| Conteúdo no pacote de registros | 11504 |
| Pendente de envio por release | 293 |
| Conteúdo na main anterior | 9441 |
| Conteúdo na release de 12/11 | 56 |

Os 293 arquivos identificados como pendentes somam 109,317,522,703 bytes. O [manifesto das gravações e dos dados pendentes](dados_release.tsv.gz) preserva os nomes, tamanhos, modos e hashes SHA-256 para conferir uma transferência posterior. A captura cobre os 24.519 caminhos da auditoria local.

No notebook que contém as gravações, a ferramenta [publicar_gravacoes.py](publicar_gravacoes.py) prepara a release em partes de 512 MiB e verifica o SHA-256 de cada anexo. Execute-a com Python 3 e GitHub CLI autenticado em uma conexão com acesso ao GitHub. O comando pode ser repetido para retomar uma transferência interrompida.

A verificação de sintaxe abrangeu 283 arquivos Python e 30 scripts shell do painel, navegação, garra e missões. Esta publicação registra o estado dos arquivos do notebook. A validação em hardware depende de ensaio separado.
