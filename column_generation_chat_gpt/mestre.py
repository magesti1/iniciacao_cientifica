"""Mestre restrito, inserção de colunas e mestre binário."""
from gurobipy import Model, GRB, Column, quicksum
from ordenacao import DEPOSITO, custos_conexoes, ciclos_desconectados


def criar_mestre(dados, *, balancear, penalidade_cobertura, penalidade_balanco,
                 limite_tempo, log=False):
    model = Model('master_problem')
    model.ModelSense = GRB.MINIMIZE
    model.Params.TimeLimit = limite_tempo
    model.Params.OutputFlag = int(log)
    mi = model.addVars(dados.V, lb=0, obj=penalidade_cobertura, name='mi')
    cobertura = {i: model.addConstr(mi[i] >= 1, name=f'cover[{i}]') for i in dados.V}
    balanco = {}
    artificiais = list(mi.values())
    if balancear:
        pos = model.addVars(dados.R, lb=0, obj=penalidade_balanco, name='s_pos')
        neg = model.addVars(dados.R, lb=0, obj=penalidade_balanco, name='s_neg')
        balanco = model.addConstrs((pos[i] - neg[i] == 0 for i in dados.R), name='balance')
        artificiais.extend(pos.values())
        artificiais.extend(neg.values())
    model.update()
    return model, cobertura, balanco, artificiais


def adicionar_coluna(model, rota, indice, cobertura, balanco):
    coefs, restrs = [], []
    for i, restr in cobertura.items():
        coef = rota.cobertura(i)
        if coef:
            coefs.append(coef)
            restrs.append(restr)
    for i, restr in balanco.items():
        coef = rota.balanco(i)
        if coef:
            coefs.append(coef)
            restrs.append(restr)
    return model.addVar(lb=0, obj=rota.custo, vtype=GRB.CONTINUOUS,
                        column=Column(coefs, restrs), name=f'y[{indice}]')


def criar_mestre_binario(dados, rotas, *, balancear, limite_tempo, log=False, ordenar=True):
    model = Model('master_binary')
    model.Params.TimeLimit = limite_tempo
    model.Params.OutputFlag = int(log)
    indices = range(len(rotas))
    y = model.addVars(indices, vtype=GRB.BINARY, name='y')
    model.setObjective(quicksum(rotas[r].custo * y[r] for r in indices), GRB.MINIMIZE)
    for i in dados.V:
        model.addConstr(quicksum(y[r] for r in indices if rotas[r].cobertura(i)) >= 1,
                        name=f'cover[{i}]')
    if balancear and not ordenar:
        for i in dados.R:
            model.addConstr(quicksum(rotas[r].balanco(i) * y[r] for r in indices) == 0,
                            name=f'balance[{i}]')
    if ordenar:
        custos = custos_conexoes(dados, rotas)
        x = model.addVars(list(custos), vtype=GRB.BINARY, name='x')
        model.setObjective(quicksum(rotas[r].custo * y[r] for r in indices)
                           + quicksum(custos[r, s] * x[r, s] for r, s in custos), GRB.MINIMIZE)
        for r in indices:
            model.addConstr(x.sum(r, '*') == y[r], name=f'sucessor[{r}]')
            model.addConstr(x.sum('*', r) == y[r], name=f'predecessor[{r}]')
        model.addConstr(x.sum(DEPOSITO, '*') == 1, name='primeira_rota')
        model.addConstr(x.sum('*', DEPOSITO) == 1, name='ultima_rota')
        model.Params.LazyConstraints = 1
        model._x_rotas = x
        model._y_rotas = y
        model._custos_conexoes = custos
        model._nos_rotas = set(indices) | {DEPOSITO}
    return model, y


def eliminar_subciclos_mestre(model, where):
    if where != GRB.Callback.MIPSOL:
        return
    valores = model.cbGetSolution(model._x_rotas)
    ativos = [a for a, valor in valores.items() if valor > 0.5]
    for ciclo in ciclos_desconectados(ativos):
        S = set(ciclo)
        fora = model._nos_rotas - S
        saidas = quicksum(model._x_rotas[i, j] for i in S for j in fora
                          if (i, j) in model._x_rotas)
        for k in S:
            model.cbLazy(saidas >= model._y_rotas[k])

