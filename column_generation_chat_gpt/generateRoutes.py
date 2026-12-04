"""Gerador enumerativo original (depósito virtual ligado ao campo)."""
from dados_problema import getCoords
from rotas import extrair_rota


def calculateDist(p1, p2, largura):
    x1, y1 = getCoords(p1, largura)
    x2, y2 = getCoords(p2, largura)
    return abs(x1 - x2) + abs(y1 - y2)


def recalcuteDists(dadosProblema):
    """Copia a matriz; O–campo recebe distância Manhattan à rua mais próxima."""
    dados = dadosProblema
    matriz = dados.custos_voo.copy()
    for p in dados.V:
        linha, coluna = getCoords(p, dados.largura)
        dist = min(linha, dados.altura - 1 - linha, coluna,
                   dados.largura - 1 - coluna, abs(coluna - dados.largura // 2))
        if dados.modo == 'tempo':
            dist *= dados.escalaGrid / dados.velocidadeDrone
        matriz[p, dados.depot] = matriz[dados.depot, p] = dist
    return matriz


def geraRotas(dadosProblema, *, max_solucoes=2000, limite_tempo=None, log=False):
    """Até max_solucoes soluções do pool, não uma enumeração ilimitada.

    Mantém o limite de visitas e o depósito virtual do gerador original.
    Retorna rotas únicas; o pool pode conter várias soluções de fluxo por rota.
    """
    import gurobipy as gp
    dados = dadosProblema
    V, O = dados.V, dados.depot
    if not V:
        return []
    nos = V + [O]
    custos = recalcuteDists(dados)
    arcos = [(i, j) for i in nos for j in nos if i != j]
    with gp.Model('Gerador_Rotas') as model:
        x = model.addVars(arcos, vtype=gp.GRB.BINARY, name='x')
        f = model.addVars(arcos, vtype=gp.GRB.INTEGER, lb=0, name='f')
        model.setObjective(gp.quicksum(custos[i, j] * x[i, j] for i, j in arcos))
        model.Params.PoolSolutions = max_solucoes
        model.Params.PoolSearchMode = 2
        model.Params.MIPGap = 0
        model.Params.MIPGapAbs = 0
        model.Params.OutputFlag = int(log)
        if limite_tempo is not None:
            model.Params.TimeLimit = limite_tempo
        visitas = gp.quicksum(x.sum('*', i) for i in V)
        model.addConstr(x.sum(O, '*') == 1)
        model.addConstr(x.sum('*', O) == 1)
        model.addConstr(visitas <= dados.maxVoos)
        if dados.modo == "tempo":
            model.addConstr(gp.quicksum(custos[i, j] * x[i, j] for i, j in arcos) <= dados.tempoMaximoDeVoo)
        model.addConstr(f.sum(O, '*') == visitas)
        for i in V:
            model.addConstr(x.sum('*', i) == x.sum(i, '*'))
            model.addConstr(x.sum('*', i) <= 1)
            model.addConstr(f.sum('*', i) - f.sum(i, '*') == x.sum('*', i))
        for i, j in arcos:
            model.addConstr(f[i, j] <= len(V) * x[i, j])
        model.optimize()
        rotas = {}
        for k in range(model.SolCount):
            model.Params.SolutionNumber = k
            ativos = [(i, j) for i, j in arcos if x[i, j].Xn > 0.5]
            if log:
                for i, j in ativos:
                    print(i, j, round(f[i, j].Xn))
                print('-' * 20)
            rota = extrair_rota(ativos, O, custos)
            rotas[rota.nos] = rota
        print(f'Gerador: {model.SolCount} soluções no pool; {len(rotas)} rotas únicas; status {model.Status}.')
        return list(rotas.values())
