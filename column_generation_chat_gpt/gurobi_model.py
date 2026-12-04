"""Modelo direto original: voos indexados, fluxo e recarga entre voos."""
from pathlib import Path
from gurobipy import Model, GRB, quicksum
from dados_problema import DadosProblema, dadosDoProblema, getCoords, isRua, isVertical, isHorizontal
from rotas import extrair_rota


def _ativar_conjuncao(model, a, b, nome):
    """Variável binária igual a 1 se e somente se a = b = 1."""
    z = model.addVar(vtype=GRB.BINARY, name=nome)
    model.addConstr(z <= a)
    model.addConstr(z <= b)
    model.addConstr(z >= a + b - 1)
    return z


def criar_modelo(dados, *, depot_estrito=False):
    """Cria o modelo sem resolver; mantém cobertura exata e limite de arcos."""
    model = Model('Drone_Routing_Aligned')
    R, V, K, O = dados.R, dados.V, dados.K, dados.depot
    nos, d, D = dados.nodes, dados.custos_voo, dados.maxVoos
    if dados.modo == "tempo":
        depot_estrito = True
    arcos = dados.arcos
    pares = [(i, j) for i in nos for j in nos if i != j]
    x = model.addVars(arcos, vtype=GRB.BINARY, name='x')
    f = model.addVars(arcos, vtype=GRB.CONTINUOUS, name='f')
    y = model.addVars(R, R, K[:-1], name='y')
    dist = model.addVars(K, name='total_drone_dist')
    model.setObjective(quicksum(dist[k] for k in K) + quicksum(y.values()), GRB.MINIMIZE)

    # 1–4. Limite de arcos, lançamento, recolhimento e balanço.
    for k in K:
        model.addConstr(quicksum(x[i, j, k] for i, j in pares) <= D, name=f'limite_arcos[{k}]')
        if depot_estrito:
            model.addConstr(x.sum(O, '*', k) == 1, name=f'saida_total[{k}]')
            model.addConstr(x.sum('*', O, k) == 1, name=f'retorno_total[{k}]')
        model.addConstr(quicksum(x[O, j, k] for j in R) == 1, name=f'saida_rua[{k}]')
        model.addConstr(quicksum(x[j, O, k] for j in R) == 1, name=f'retorno_rua[{k}]')
        for i in V + R:
            model.addConstr(x.sum('*', i, k) == x.sum(i, '*', k), name=f'balanco[{i},{k}]')
        voo = quicksum(d[i, j] * x[i, j, k] for i, j in pares)
        if dados.modo == 'distancia':
            model.addConstr(dist[k] == voo, name=f'distancia[{k}]')
        else:
            model.addConstr(dist[k] >= voo, name=f'tempo_drone[{k}]')
            model.addConstr(dist[k] <= dados.tempoMaximoDeVoo, name=f'autonomia[{k}]')

    # 5. Cada ponto de campo é coberto exatamente uma vez.
    for i in V:
        model.addConstr(x.sum('*', i, '*') == 1, name=f'cobertura[{i}]')

    # 6. O caminhão deve conseguir alcançar o ponto de recolhimento.
    # O próprio lado direito é um Big M válido, pois dist >= 0.
    for k in K:
        for i in R:
            for j in R:
                if i == j:
                    continue
                z = _ativar_conjuncao(model, x[O, i, k], x[j, O, k], f'premise_k{k}_i{i}_iprime{j}')
                model.addConstr(dist[k] >= dados.custo_trator(i, j) * z,
                                name=f'tractor_min_time_k{k}_i{i}_iprime{j}')

    # 7. Fluxo de uma mercadoria: elimina subciclos desconectados.
    for k in K:
        model.addConstr(quicksum(f[O, j, k] for j in R) == D - 1, name=f'carga_inicial[{k}]')
        for i, j in pares:
            model.addConstr(f[i, j, k] <= (D - 1) * x[i, j, k])
        for i in R + V:
            model.addConstr(f.sum('*', i, k) - f.sum(i, '*', k) == x.sum('*', i, k))

    # 8. Transição entre dois voos consecutivos: viagem e carregamento.
    for k in K[:-1]:
        for i in R:
            for j in R:
                z = _ativar_conjuncao(model, x[i, O, k], x[O, j, k + 1], f'trans_k{k}_i{i}_ip{j}')
                intervalo = max(dados.custo_trator(i, j), dados.T_c)
                model.addConstr(y[i, j, k] >= intervalo * z, name=f'y_gap_min_k{k}_i{i}_ip{j}')
    return model, x


def runModel(dadosProblema, *, arquivo_start='solucao_inicial.sol', limite_tempo=None, log=True, depot_estrito=False):
    dados = dadosProblema
    model, x = criar_modelo(dados, depot_estrito=depot_estrito)
    model._depot_estrito = depot_estrito or dados.modo == "tempo"
    model.Params.TimeLimit = (120 if dados.firstSolution else 300) if limite_tempo is None else limite_tempo
    model.Params.OutputFlag = int(log)
    model.update()
    if not dados.firstSolution and arquivo_start is not None and Path(arquivo_start).is_file():
        model.read(str(arquivo_start))
    model.optimize()
    if dados.firstSolution and arquivo_start is not None and model.SolCount > 0:
        Path(arquivo_start).parent.mkdir(parents=True, exist_ok=True)
        model.write(str(arquivo_start))
    return model, x


def extrair_rotas_direto(dados, model, x):
    if model.SolCount == 0:
        return []
    arcos_voos = {k: [] for k in dados.K}
    for (i, j, k), var in x.items():
        if var.X > 0.5:
            arcos_voos[k].append((i, j))
    from rotas import Rota
    rotas = [extrair_rota(arcos_voos[k], dados.depot, dados.custos_voo) for k in dados.K]
    return [Rota(r.nos, dados.custo_operacao(r.nos)) for r in rotas]


# Funções antigas delegam para o módulo comum de exportação.
def geraArquivoTexto(dadosProblema, model, folderName, x):
    from resultados import exportar_direto
    return exportar_direto(dadosProblema, model, x, folderName, imagem=False)


def geraImagemRotas(dadosProblema, model, folderName, x):
    from resultados import exportar_direto
    return exportar_direto(dadosProblema, model, x, folderName, texto=False)
