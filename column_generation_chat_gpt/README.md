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
- Mestre CG não foi alterado: cobertura >=1, balanço conforme método; sem ordenação global, K ou recarga. As penalidades originais foram mantidas, mas podem precisar de ajuste segundo as unidades.
- A geometria rodoviária legada foi preservada; --geometria-corrigida seleciona a opção já existente. A antiga matriz híbrida tempos permanece disponível por compatibilidade, mas não é usada no novo cálculo de custos de voo.
- Custo de rota extraído recalculado pela mesma regra de custo, evitando folga de variável de tempo do pool.
- Resultados separados por modo e limite, com unidades e parâmetros no cabeçalho.

## Verificação

`python -m unittest -v test_modos` (8 testes de dados e CLI); `python -m compileall -q .`. Gurobipy não está instalado no ambiente de preparação: nenhuma otimização foi executada. Recomenda-se comparar o modo distância com o código antigo em instâncias pequenas e testar o modo tempo com log antes de substituir a versão de trabalho.

## Mestre binário com ordenação de voos

Por padrão, a CG permanece inalterada, mas o mestre inteiro seleciona e ordena
os voos simultaneamente. `x[r,s]` indica que s sucede r. O nó fictício -1
representa início/fim livres, sem custo de acesso ou retorno físico. Cada voo
selecionado tem um predecessor e um sucessor; há uma saída e uma entrada no nó
fictício. Lazy constraints em MIPSOL eliminam ciclos desconectados. A função
objetivo soma custos dos voos e custos do trator entre voos consecutivos.
A transição usa `dados.custo_trator(fim, inicio)` (alpha vezes distância no
modo distância, minutos no modo tempo). Não inclui recarga. O balanço antigo
por pontos físicos não é imposto no mestre binário ordenado, pois as transições
permitem encontros em pontos diferentes; a configuração da CG não muda.
A cobertura continua >= 1 (Set Covering). Nenhuma restrição de K foi adicionada.

Exemplo: `python main.py --metodo cg-sem-balanco --modo tempo --log-solver`.
Para recuperar o mestre binário anterior, acrescente `--mestre-sem-ordem`.
Os relatórios informam a sequência das colunas e custos de transição.
A solução é restrita às colunas geradas; não é Branch-and-Price. Para operação
fisicamente sincronizada, não desative a sincronização durante os voos.

Validação: 13 testes de funções independentes do Gurobi e compilação Python
bem-sucedidos. Otimização e callback não executados (gurobipy indisponível).
Base: pacote ic_dois_modos, não o HEAD do GitHub (acesso indisponível).
