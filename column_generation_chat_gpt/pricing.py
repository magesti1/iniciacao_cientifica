"""Subproblema comum às duas versões de geração de colunas."""
from dataclasses import dataclass, field
from math import inf
from gurobipy import Model, GRB, quicksum
from rotas import Rota, extrair_rota, subtour

EPS = 1e-6


@dataclass
class ResultadoPricing:
    rotas: list[Rota]
    status: int
    melhor_custo: float | None
    limite_inferior: float | None
    solucoes: list[tuple[Rota, float]] = field(default_factory=list)

    @property
    def sem_colunas_negativas(self):
        return (self.status == GRB.INFEASIBLE or
                (self.limite_inferior is not None and self.limite_inferior >= -EPS))


def subtourelim(model, where):
    """Para cada ciclo sem O, impõe saída se algum nó do ciclo for visitado."""
    if where != GRB.Callback.MIPSOL:
        return
    x, nos, O = model._vars, model._nos, model._depot
    valores = model.cbGetSolution(x)
    sucessores = {i: j for (i, j), valor in valores.items() if valor > 0.5}
    for ciclo in subtour(sucessores, sucessores):
        if O in ciclo:
            continue
        fora = set(nos) - set(ciclo)
        saida = quicksum(x[i, j] for i in ciclo for j in fora)
        for k in ciclo:
            visita = quicksum(x[j, k] for j in nos if j != k)
            model.cbLazy(saida >= visita)


def ajustes_duais_arcos(dados, pi, sigma):
    O = dados.depot
    ajustes = {(i, j): -pi.get(j, 0) for j in dados.V for i in dados.nodes if i != j}
    for i in dados.R:
        ajustes[O, i] = -sigma.get(i, 0)
        ajustes[i, O] = sigma.get(i, 0)
    return ajustes


def resolver_subproblema(dados, custos, pi, sigma=None, *, sincronizar_voo=True,
                        limite_tempo=120, max_solucoes=100, log=False, coletar_solucoes=False):
    R, O, nos = dados.R, dados.depot, dados.nodes
    pi = pi or {}
    sigma = sigma or {}
    arcos = [(i, j) for i in nos for j in nos if i != j]
    ajustes = ajustes_duais_arcos(dados, pi, sigma)
    with Model('subproblema') as model:
        x = model.addVars(arcos, vtype=GRB.BINARY, name='x')
        total = model.addVar(lb=0, ub=dados.limite_voo, name='custoTotal')
        model.Params.OutputFlag = int(log)
        model.Params.LazyConstraints = 1
        model.Params.TimeLimit = limite_tempo
        model.Params.PoolSolutions = max_solucoes
        model.setObjective(total + quicksum(ajuste * x[arco]
                                            for arco, ajuste in ajustes.items() if ajuste),
                           GRB.MINIMIZE)

        # A rota sai e retorna por uma rua; O é um nó artificial.
        model.addConstr(quicksum(x[O, i] for i in R) == 1, name='sair_depot')
        model.addConstr(quicksum(x[i, O] for i in R) == 1, name='chegar_depot')
        for i in nos:
            model.addConstr(x.sum('*', i) == x.sum(i, '*'), name=f'balanco[{i}]')
            model.addConstr(x.sum('*', i) <= 1, name=f'grau[{i}]')
        voo = quicksum(custos[i, j] * x[i, j] for i, j in arcos)
        if dados.modo == 'distancia':
            # Modelo original: distância real, não um máximo entre os veículos.
            model.addConstr(total == voo, name='distancia_drone')
            for i, j in arcos:
                if i < j:
                    model.addConstr(x[i, j] + x[j, i] <= 1)
        else:
            model.addConstr(total >= voo, name='tempo_drone')
        if sincronizar_voo:
            for i in R:
                for j in R:
                    if i != j:
                        model.addConstr(total >= dados.custo_trator(i, j) *
                                        (x[O, i] + x[j, O] - 1),
                                        name=f'sincronizacao[{i},{j}]')
        model._vars, model._nos, model._depot = x, nos, O
        model.optimize(subtourelim)
        status = model.Status
        melhor = model.ObjVal if model.SolCount else None
        limite = None
        if status == GRB.INFEASIBLE:
            limite = inf
        elif status in (GRB.OPTIMAL, GRB.TIME_LIMIT, GRB.INTERRUPTED, GRB.NODE_LIMIT,
                        GRB.SOLUTION_LIMIT):
            limite = model.ObjBound
        rotas = {}
        solucoes = []
        for k in range(model.SolCount):
            model.Params.SolutionNumber = k
            arcos_ativos = [(i, j) for i, j in arcos if x[i, j].Xn > 0.5]
            rota = extrair_rota(arcos_ativos, O, custos)
            rota = Rota(rota.nos, dados.custo_operacao(rota.nos, sincronizar_voo))
            if coletar_solucoes:
                solucoes.append((rota, model.PoolObjVal))
            if rota.custo_reduzido(pi, sigma) < -EPS:
                rotas[rota.nos] = rota
        return ResultadoPricing(list(rotas.values()), status, melhor, limite, solucoes)
