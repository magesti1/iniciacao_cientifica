"""Mestre restrito, inserção de colunas e mestre binário."""
from gurobipy import Model, GRB, Column, quicksum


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


def criar_mestre_binario(dados, rotas, *, balancear, limite_tempo, log=False):
    model = Model('master_binary')
    model.Params.TimeLimit = limite_tempo
    model.Params.OutputFlag = int(log)
    indices = range(len(rotas))
    y = model.addVars(indices, vtype=GRB.BINARY, name='y')
    model.setObjective(quicksum(rotas[r].custo * y[r] for r in indices), GRB.MINIMIZE)
    for i in dados.V:
        model.addConstr(quicksum(y[r] for r in indices if rotas[r].cobertura(i)) >= 1,
                        name=f'cover[{i}]')
    if balancear:
        for i in dados.R:
            model.addConstr(quicksum(rotas[r].balanco(i) * y[r] for r in indices) == 0,
                            name=f'balance[{i}]')
    return model, y
