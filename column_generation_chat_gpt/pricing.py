"""Subproblema comum às duas versões de geração de colunas."""
from dataclasses import dataclass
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


def resolver_subproblema(dados, pi, sigma=None, *, sincronizar_voo=True,
                        limite_tempo=120, max_solucoes=100, log=False):
    R, V, O, nos = dados.R, dados.V, dados.depot, dados.nodes
    pi = pi or {}
    sigma = sigma or {}
    arcos = [(i, j) for i in nos for j in nos if i != j]
    with Model('subproblema') as model:
        x = model.addVars(arcos, vtype=GRB.BINARY, name='x')
        #dist = model.addVar(lb=0, name='distTotal')
        tempo = model.addVar(lb=0, ub=dados.tempoMaximoDeVoo, name='tempoTotal')
        model.Params.OutputFlag = int(log)
        model.Params.LazyConstraints = 1
        model.Params.TimeLimit = limite_tempo
        model.Params.PoolSolutions = max_solucoes
        model.setObjective(tempo - quicksum(pi[i] * x.sum('*', i) for i in V)
                           - quicksum(sigma.get(i, 0) * (x[O, i] - x[i, O]) for i in R),
                           GRB.MINIMIZE)

        # A rota sai e retorna por uma rua; O é um nó artificial.
        model.addConstr(quicksum(x[O, i] for i in R) == 1, name='sair_depot')
        model.addConstr(quicksum(x[i, O] for i in R) == 1, name='chegar_depot')
        for i in nos:
            model.addConstr(x.sum('*', i) == x.sum(i, '*'), name=f'balanco[{i}]')
            model.addConstr(x.sum('*', i) <= 1, name=f'grau[{i}]')
        tempo_drone = quicksum(
        dados.temposDrone[i, j] * x[i, j]
        for i, j in arcos
        )

        model.addConstr(
            tempo >= tempo_drone,
            name='tempo_drone'
        )


        if sincronizar_voo:
            for i in R:
                for i_prime in R:
                    if i != i_prime:
                        model.addConstr(
                            tempo >=
                            dados.temposTrator[i, i_prime]
                            * (x[O, i] + x[i_prime, O] - 1)
                        )
        # Restrição original, inclusive os pares envolvendo O.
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
        for k in range(model.SolCount):
            model.Params.SolutionNumber = k
            if model.PoolObjVal >= -EPS:
                continue
            arcos_ativos = [(i, j) for i, j in arcos if x[i, j].Xn > 0.5]
            rota = extrair_rota(arcos_ativos, O, dados.temposDrone)
            tempo_drone = rota.custo

            tempo_trator = dados.temposTrator[rota.inicio, rota.fim]

            custo = tempo_drone

            if sincronizar_voo:
                custo = max(tempo_drone, tempo_trator)


            rota = Rota(rota.nos, custo)

            if rota.custo_reduzido(pi, sigma) < -EPS:
                rotas[rota.nos] = rota
        return ResultadoPricing(list(rotas.values()), status, melhor, limite)
