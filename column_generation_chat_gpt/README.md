# IC — seleção de distância ou tempo

Base: últimos arquivos Python enviados no chat, não o HEAD do GitHub (inacessível nesta sessão). Faça diff com a sua versão antes de substituir os arquivos. Não foi efetuado commit ou push.

## Execução

```bash
python main.py --metodo cg --modo distancia --instancia 12 12 2 20 --alpha 2
python main.py --metodo cg --modo tempo --instancia 12 12 2 20 --velocidade-drone 330 --velocidade-trator 150 --tempo-maximo-voo 60 --escala-grid 1000
```

`tempo` é o padrão. `--modo` é independente de `--metodo` (cg, cg-sem-balanco, cg-sem-sync, direto, enumerar). Também se pode usar `DadosProblema(..., modo='distancia')`.

- Distância CG: matriz legada, custo igual à distância percorrida, limite maxDistancia, sincronização distância >= alpha * distância rodoviária, restauração da restrição antipar do pricing antigo. A antiga restrição duplicada de distância foi omitida. Unidades de grade. Sem sincronização em cg-sem-sync.
- Tempo CG: distâncias euclidianas do drone, rodoviárias do trator, velocidades em m/min, escala em metros, custo max(tempo de voo, tempo de trator) quando sincronizado; duração da operação limitada a tempoMaximoDeVoo. Alpha não entra nesse cálculo. Sem sincronização: custo do voo apenas. O nó O permanece artificial, com arcos para estradas de custo zero. A restrição de grau continua impedindo início e fim iguais em voo não vazio; isso não foi alterado.
- Direto: modo distância mantém o modelo legado (limite de arcos maxVoos, não maxDistancia); modo tempo usa custo sincronizado e limite temporal, preserva limite de arcos e fluxo, usa depósito estrito e transições max(tempo de trator, recarga). Recarga em minutos no modo tempo, unidades equivalentes à distância no modo legado.
- Enumerar: mantém depósito virtual e limite de visitas; em tempo converte também a aproximação Manhattan até a estrada em minutos e aplica a autonomia. Não modela sincronização de encontros.
- Mestre CG mantém cobertura >= 1 e usa a penalidade de cobertura para iniciar a geração de colunas.
- A geometria rodoviária legada foi preservada; --geometria-corrigida seleciona a opção já existente. A antiga matriz híbrida tempos permanece disponível por compatibilidade, mas não é usada no novo cálculo de custos de voo.
- Custo de rota extraído recalculado pela mesma regra de custo, evitando folga de variável de tempo do pool.
- Resultados separados por modo e limite, com unidades e parâmetros no cabeçalho.

## Verificação

`python -m unittest -v test_modos` (8 testes de dados e CLI); `python -m compileall -q .`. Gurobipy não está instalado no ambiente de preparação: nenhuma otimização foi executada. Recomenda-se comparar o modo distância com o código antigo em instâncias pequenas e testar o modo tempo com log antes de substituir a versão de trabalho.

## Pricing com labeling

O pricing padrão de `cg`, `cg-sem-balanco` e `cg-sem-sync` usa a cópia de
`labeling_algorithm.cpp` desta pasta. O Python compila a cópia com `g++` uma
vez por instância. A cada iteração, grava um CSV temporário com os duais atuais
e lê as rotas emitidas pelo C++.

O Python recalcula o custo reduzido das candidatas. A cada iteração, adiciona
no máximo uma rota, a de menor custo reduzido entre as novas rotas elementares,
viáveis e com custo reduzido negativo. Quando o labeling para de produzir
novas colunas, o encerramento fica registrado sem certificado de otimalidade.
Use `--solver-pricing gurobi` para executar o pricing pelo modelo de
programação inteira.

## Exportar o primeiro pricing para o labeling

```bash
python column_generation_chat_gpt/main.py --metodo cg --modo distancia \
  --instancia 5 4 2 10 --exportar-pricing
```

A opção resolve o mestre relaxado inicial para obter os duais, executa o
pricing de referência do Gurobi uma vez e grava `pricing.csv` na pasta do
experimento.
O CSV usa vírgula como separador e ponto decimal. A coluna `tipo` identifica
cada registro.

- `info` contém parâmetros em `chave,valor`, incluindo depósito, modo, limite
  de voo, sincronização e status do Gurobi.
- `arco` contém uma célula da matriz por par `origem,destino`, sem diagonal.
  Use os registros com `permitido=1`. A coluna `custo_reduzido` é
  `custo_voo + ajuste_dual`. `custo_trator` está disponível para pares de rua
  e vale zero quando o lançamento e o recolhimento coincidem.
- `solucao` contém uma solução encontrada pelo Gurobi no pool. A coluna
  `rota` lista os nós separados por espaços, com o depósito nas duas pontas.
  `custo_reduzido` é o custo recalculado da rota, e `objetivo_solver` é o
  valor registrado pelo Gurobi para a solução.

Para reproduzir o objetivo em **tempo com sincronização**, some os custos
reduzidos dos arcos da rota e adicione
`max(0, custo_trator(lancamento, recolhimento) - soma_custo_voo)`.
O limite de voo se aplica ao máximo entre a soma de voo e o custo do
caminhão. Em **distância com sincronização**, o custo do caminhão é um limite
inferior para a soma de voo, e o objetivo reduzido é a soma dos custos
reduzidos dos arcos. Em distância, o pricing também proíbe selecionar os
dois sentidos de um mesmo arco. Com `--metodo cg-sem-sync`, use apenas a
soma de voo como recurso e a soma dos custos reduzidos como objetivo.

## Mestre com balanço (`--metodo cg`)

O mestre relaxado usa `X[i,j]` contínua e não negativa para representar
os deslocamentos entre pontos de rua.
O depósito artificial `O` tem arcos de custo zero com todos os pontos de rua
e recebe e envia uma unidade de fluxo. Os arcos físicos custam
`dados.custo_trator(i, j)` por passagem.

Em cada ponto de rua, saídas de `X` menos entradas de `X`, somadas aos
recolhimentos menos lançamentos dos voos selecionados, dão zero. O código
multiplica essa equação por −1 para preservar os coeficientes e a convenção
de sinais do pricing. O balanço permite subciclos no relaxamento. A função
objetivo soma custos das operações e dos arcos `X`. A cobertura continua
>= 1, sem restrição de K ou recarga.

## Mestre binário ordenado

Todos os métodos de CG usam o mesmo mestre inteiro para selecionar e ordenar
os voos simultaneamente. `x[r,s]` indica que s sucede r. O nó fictício -1
representa início/fim livres, sem custo de acesso ou retorno físico. Cada voo
selecionado tem um predecessor e um sucessor; há uma saída e uma entrada no nó
fictício. Lazy constraints em MIPSOL eliminam ciclos desconectados. A função
objetivo soma custos dos voos e custos do trator entre voos consecutivos.
A transição usa `dados.custo_trator(fim, inicio)` (alpha vezes distância no
modo distância, minutos no modo tempo). Não inclui recarga.
A cobertura continua >= 1 (Set Covering). Nenhuma restrição de K foi adicionada.

Exemplo: `python main.py --metodo cg-sem-balanco --modo tempo --log-solver`.
Os relatórios informam a sequência das colunas e custos de transição.
A solução é restrita às colunas geradas; não é Branch-and-Price. Para operação
fisicamente sincronizada, não desative a sincronização durante os voos.

Validação: 13 testes de funções independentes do Gurobi e compilação Python
bem-sucedidos. Otimização e callback não executados (gurobipy indisponível).
Base: pacote ic_dois_modos, não o HEAD do GitHub (acesso indisponível).
