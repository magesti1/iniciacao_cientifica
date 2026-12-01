# IC — Cobertura de campo com caminhão e drone

Refatoração dos cinco arquivos fornecidos. A nomenclatura `R`, `V`, `K`, `O`, `alpha`, `T_c`, `x`, `f`, `y`, `pi` e `sigma` foi preservada nos modelos para facilitar a comparação com a formulação matemática. `K` representa voos sucessivos de um drone, não uma frota de drones.

## Estrutura

| Arquivo | Responsabilidade |
| --- | --- |
| `main.py` | Entrada de dados e escolha do método; executa e salva os resultados. |
| `dados_problema.py` | Classe `DadosProblema`, grade, conjuntos e matriz de distâncias. |
| `gurobi_model.py` | Modelo direto por arcos e voos indexados, sincronização, fluxo e recarga; MIP start. |
| `generateRoutes.py` | Matriz com depósito virtual ligado ao campo e gerador enumerativo por pool. |
| `column_generation.py` | Interface da versão com balanço no mestre. |
| `column_generation_no_sync.py` | Interface da versão sem balanço no mestre (mantém sincronização durante o voo por padrão). |
| `geracao_colunas.py` | Iterações da CG, parâmetros, estado por instância e resolução do mestre binário restrito. |
| `mestre.py` | Construção do LP restrito, coeficientes das colunas e mestre binário. |
| `pricing.py` | Subproblema de custo reduzido e callback de eliminação de subciclos. |
| `rotas.py` | Estrutura `Rota`, extração, custos reduzidos e circuitos de encontros. |
| `resultados.py` | Exportação compartilhada de texto e PNG. |
| `tests/` | Testes básicos e testes de integração com Gurobi. |

Não há listas de rotas, custos ou coeficientes globais mutáveis entre instâncias. A classe de configuração é imutável; cada execução devolve seu próprio resultado.

## Instalação e execução

Python 3.10 ou superior e uma instalação licenciada do Gurobi são necessários para otimizar os modelos. Dentro da pasta do projeto:

```bash
python -m pip install -r requirements.txt
python main.py --help
```

O comportamento interativo padrão é o mesmo da execução ativa do `main.py` original (CG com balanço). Digite os quatro números separados por espaço; `0 0` encerra. Também é possível fornecer uma instância diretamente:

```bash
python main.py --metodo cg --instancia 5 5 3 12
python main.py --metodo cg-sem-balanco --instancia 5 5 3 12
python main.py --metodo cg-sem-sync --instancia 5 5 3 12
python main.py --metodo direto --instancia 5 5 3 12 --max-voos 8
python main.py --metodo enumerar --instancia 5 5 3 12 --max-voos 4 --pool 100
```

São exemplos de invocação, não benchmarks com viabilidade/otimalidade previamente comprovadas. Para um teste mínimo, `4 3 1 4 --alpha 0` possui um único ponto de campo.

Os limites originais da CG foram mantidos (segundos por resolução do mestre e do pricing, respectivamente: 1800/120 com balanço, 600/60 sem balanço). Os limites, penalidades e tamanho do pool são configuráveis. Exemplo:

```bash
python main.py --metodo cg --instancia 7 7 4 15 --tempo-mestre 300 --tempo-pricing 60 --penalidade 500000 --pool 100
```

A execução direta usa uma primeira otimização de 120 s e uma segunda de 300 s com o arquivo `.sol` como MIP start, como no original. Use `--sem-mip-start` para executar somente a segunda etapa, ou `--tempo-inicial` e `--tempo-mestre` para alterar os limites. Não é mais necessário apagar um arquivo global de solução anterior. O módulo externo `two_opt.py` não foi fornecido; o trecho comentado que o chamava não foi reimplementado. Não se declara aplicação de 2-opt nos relatórios.

### Uso como módulos

```python
from dados_problema import DadosProblema
from column_generation import columnGeneration, solveBinaryMasterProblem

dados = DadosProblema(5, 5, 3, 12, True, 2, 1)
resultado = columnGeneration(dados)
inteiro = solveBinaryMasterProblem(dados, resultado)
```

A versão sem balanço possui a mesma interface, importando de `column_generation_no_sync`. A segunda função agora recebe explicitamente o resultado da primeira (em vez de ler globais). Passe `folderName=None` para não exportar os resultados. `gurobi_model.dadosDoProblema`, `runModel`, `geraArquivoTexto`, `geraImagemRotas`, `generateRoutes.geraRotas` e `recalcuteDists` mantêm os nomes originais. O gerador agora também devolve uma lista de `Rota` com `nos` e `custo`.

## Formulações preservadas e diferenças importantes

| Propriedade | Direto | CG com balanço | CG sem balanço (original no_sync) | CG sem sync (opcional) |
| --- | --- | --- | --- | --- |
| Cobertura de campo | = 1 | >= 1 | >= 1 | >= 1 |
| Limite de arcos no voo | Sim | Não | Não | Não |
| Limite de distância no voo | Não | Sim | Sim | Sim |
| Sincronização durante o voo | Sim | Sim | Sim | Não |
| Balanço lançamento/recolhimento entre rotas | Não (voos ordenados e transições explícitas) | Sim | Não | Não |
| K voos obrigatórios | Sim | Não | Não | Não |
| Recarga e deslocamento entre voos no objetivo | Sim | Não | Não | Não |

O gerador enumerativo tem outra interpretação: o depósito virtual se liga diretamente ao campo, usa o limite de visitas `maxVoos` e não seleciona encontros de lançamento/recolhimento. O pool contém até 2000 soluções por padrão (podem existir muitas outras; fluxos diferentes podem gerar a mesma rota). O pool do pricing mantém o modo de busca padrão do Gurobi e não promete gerar todas as rotas negativas.

**Atenção à pesquisa:** as formulações originais não são equivalentes. A CG com balanço impõe conservação do número de lançamentos e recolhimentos por ponto da estrada, mas isso pode permitir circuitos desconexos. Não garante uma única sequência de voos do mesmo drone/caminhão com recarga, nem impõe K. O código identifica circuitos de encontros e alerta quando há mais de um; não adiciona silenciosamente novas restrições. Uma rota individual respeita o limite de distância e, quando habilitado, `distTotal >= alpha * d[inicio,fim]` usando a mesma matriz original. A execução sem balanço não garante continuidade entre os voos. Para comparar métodos como algoritmos exatos do mesmo problema físico, será necessário alinhar as formulações com o orientador.

O depósito `O` é virtual. O anti-par `x[i,j] + x[j,i] <= 1` do pricing foi mantido inclusive para O; assim, um voo com lançamento e recolhimento na mesma rua não é permitido pelo pricing original (mas o direto permite). Arcos entre pontos de rua usam a métrica rodoviária original também no custo do drone. Esses pontos não foram reinterpretados.

## Correções e decisões explícitas

- **`maxVoos` ausente:** inicializado como o quarto parâmetro convertido para inteiro, salvo valor explícito `--max-voos`. No direto, continua sendo número máximo de arcos (inclusive O); no gerador, número de visitas; na CG, `maxDistancia` é distância. Não foi convertida a restrição do direto para distância.
- **Distâncias:** por padrão, os mesmos valores do original. O original usa `altura` e `largura` em vez de `altura-1` e `largura-1` em desvios pela borda; a opção `--geometria-corrigida` corrige isso, alterando os custos. Não é aplicada por padrão.
- **Depósito direto:** o original obriga saída/retorno por uma rua, mas permite arcos adicionais O–campo com custo 1 milhão. Por padrão preservamos esse comportamento. A opção `--depot-estrito` impõe exatamente uma saída e uma entrada totais e elimina esses arcos adicionais. Se uma solução legada não puder ser interpretada como voos físicos, o relatório guarda seus arcos e alerta, sem produzir imagem enganosa.
- **Big M das implicações do direto:** substituído por `dist >= alpha*d*z` e `y >= max(alpha*d,T_c)*z`, usando a conjunção binária original. São equivalentes à implicação pretendida, sem o risco do Big M fixo 200 ser insuficiente para instâncias maiores. A relaxação LP pode ficar mais forte; a comparação de desempenho com o código antigo não é estritamente idêntica.
- **Pricing:** elimina restrição de distância duplicada (a matriz é simétrica), elimina duplicações da restrição anti-par, mantém o callback e confere cada custo reduzido do pool individualmente. A escolha de rota usa todos os arcos, sem laço infinito. O mestre usa os coeficientes de cobertura e balanço da rota, na mesma ordem de suas restrições.
- **Status:** só usa duais se o mestre LP estiver ótimo. Para o pricing, uma solução incumbente não negativa sem bound suficiente não certifica convergência; se houver colunas negativas válidas elas são inseridas mesmo com limite de tempo. Duplicatas são rejeitadas, e se não houver novas colunas nem prova, o algoritmo termina explicitamente sem certificação. Nenhum `.X` é lido quando não existe solução.
- **Artificiais:** penalidades originais (500000 e 10000 com balanço; 50 sem balanço) foram preservadas. Se a penalidade for insuficiente, podem restar artificiais positivas; isso não comprova inviabilidade original. Somente convergência com artificiais numericamente nulas certifica a relaxação original, dentro da tolerância. O mestre binário não inclui artificiais.
- **Ótimo inteiro:** resolver o mestre binário com as colunas geradas na raiz é uma heurística de solução inteira para o modelo completo, e pode ser inviável no conjunto restrito. Não é Branch-and-Price. Um status ótimo e gap zero do mestre restrito valem para esse conjunto de colunas, não automaticamente para todas as rotas possíveis.

## Resultados

Cada execução do CLI cria uma pasta própria, por exemplo `solutions/cg/5x5_k3_d12_a12/<data-hora>/`. O arquivo `resultado.txt` informa parâmetros, status, objetivos, tempo, cobertura, rotas e (na CG) número de colunas, iterações, motivo de parada, artificiais e distinção entre bound do mestre restrito e LP. `rotas.png` é salvo quando existe uma solução representável (no enumerador, mostra todas as rotas retornadas, não uma solução de cobertura). Setas representam arcos do modelo, e não a trajetória física do caminhão; arcos O são omitidos. Os marcadores mostram lançamento/recolhimento quando há encontros reais. Uma execução não sobrescreve outra.

## Testes

```bash
python -m unittest discover -s tests -v
```

Validação realizada nesta refatoração: compilação sintática, ajuda do CLI, 9 testes básicos aprovados (dados, distâncias, coeficientes, subciclos, rotas, circuitos e PNG); comparação automatizada da matriz legada com a original em 81 grades, 85.356 entradas. Quatro testes de integração foram ignorados porque não há `gurobipy` instalado neste ambiente e a instalação não estava disponível. Execute-os no ambiente Gurobi licenciado para verificar os modelos. Não houve execução real dos modelos otimizadores nesta entrega.
