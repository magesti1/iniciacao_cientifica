"""Motor de geração de colunas: sem estado global e com status explícitos."""
from dataclasses import dataclass, replace
from time import perf_counter
from gurobipy import GRB
from mestre import criar_mestre, adicionar_coluna, criar_mestre_binario, eliminar_subciclos_mestre
from ordenacao import extrair_ordem
from pricing import EPS, resolver_subproblema
from rotas import Rota


@dataclass(frozen=True)
class ConfiguracaoCG:
    balancear: bool = True
    sincronizar_voo: bool = True
    penalidade_cobertura: float = 500000
    penalidade_balanco: float = 10000
    tempo_mestre: float = 1800
    tempo_pricing: float = 120
    max_solucoes: int = 100
    max_iteracoes: int = 10000
    log_solver: bool = False
    ordenar_mestre: bool = True


COM_BALANCO = ConfiguracaoCG()
SEM_BALANCO = replace(COM_BALANCO, balancear=False, penalidade_cobertura=50000,
                      tempo_mestre=600, tempo_pricing=60)


@dataclass
class ResultadoCG:
    dados: object
    config: ConfiguracaoCG
    rotas: list[Rota]
    valores: list[float]
    objetivo: float | None
    artificiais: float | None
    iteracoes: int
    motivo: str
    convergiu: bool
    tempo: float

    @property
    def relaxacao_original_certificada(self):
        return self.convergiu and self.artificiais is not None and self.artificiais <= EPS


@dataclass
class ResultadoInteiro:
    cg: ResultadoCG
    status: int
    objetivo: float | None
    selecionadas: list[Rota]
    limite: float | None
    gap: float | None
    tempo: float
    ordem: list[int] | None = None
    custo_transicoes: float | None = None


def gerar_colunas(dados, config=COM_BALANCO):
    if (config.penalidade_cobertura <= 0 or config.penalidade_balanco <= 0
            or min(config.tempo_mestre, config.tempo_pricing, config.max_iteracoes, config.max_solucoes) <= 0):
        raise ValueError('Penalidades, limites e quantidades devem ser positivos.')
    inicio = perf_counter()
    custos = dados.custos_voo
    rotas, vars_y, vistas = [], [], set()
    valores, objetivo, artificiais = [], None, None
    convergiu = False
    motivo = 'Limite de iterações'
    model, cobertura, balanco, vars_art = criar_mestre(
        dados, balancear=config.balancear, penalidade_cobertura=config.penalidade_cobertura,
        penalidade_balanco=config.penalidade_balanco, limite_tempo=config.tempo_mestre, log=config.log_solver)
    with model:
        for iteracao in range(1, config.max_iteracoes + 1):
            model.optimize()
            if model.Status != GRB.OPTIMAL:
                motivo = f'Mestre LP não ótimo (status {model.Status})'
                objetivo, artificiais, valores = None, None, []
                break
            objetivo = model.ObjVal
            valores = [var.X for var in vars_y]
            artificiais = sum(var.X for var in vars_art)
            pi = {i: restr.Pi for i, restr in cobertura.items()}
            sigma = {i: restr.Pi for i, restr in balanco.items()}
            pricing = resolver_subproblema(dados, custos, pi, sigma,
                       sincronizar_voo=config.sincronizar_voo, limite_tempo=config.tempo_pricing,
                       max_solucoes=config.max_solucoes, log=config.log_solver)
            novas = [rota for rota in pricing.rotas if rota.nos not in vistas]
            print(f'Iteração {iteracao:03d} | LP {objetivo:.6f} | '
                  f'Artificiais {artificiais:.6g} | RC {pricing.melhor_custo} | '
                  f'Novas {len(novas)} | Total {len(rotas)} | Pricing status {pricing.status}')
            if not novas:
                convergiu = pricing.sem_colunas_negativas
                motivo = ('Ausência de colunas negativas certificada' if convergiu else
                          'Pricing sem nova coluna negativa, mas sem prova de otimalidade')
                break
            for rota in novas:
                vars_y.append(adicionar_coluna(model, rota, len(rotas), cobertura, balanco))
                rotas.append(rota)
                vistas.add(rota.nos)
            model.update()
        else:
            # As últimas colunas ainda não estavam no LP resolvido.
            model.optimize()
            if model.Status == GRB.OPTIMAL:
                objetivo = model.ObjVal
                valores = [var.X for var in vars_y]
                artificiais = sum(var.X for var in vars_art)
            else:
                objetivo, artificiais, valores = None, None, []
    resultado = ResultadoCG(dados, config, rotas, valores, objetivo, artificiais,
                            iteracao, motivo, convergiu, perf_counter() - inicio)
    print(motivo)
    if artificiais is not None and artificiais > EPS:
        print('Atenção: artificiais positivas; não é prova de inviabilidade do problema original.')
    for r, valor in enumerate(valores):
        if valor > EPS:
            print(f'y[{r}]={valor:.6f} | {rotas[r].nos} | custo {rotas[r].custo:.6f}')
    return resultado


def resolver_mestre_binario(dados, resultado):
    if resultado.dados is not dados:
        raise ValueError('O resultado da CG pertence a outra instância.')
    inicio = perf_counter()
    config = resultado.config
    model, y = criar_mestre_binario(dados, resultado.rotas, balancear=config.balancear,
                                    limite_tempo=config.tempo_mestre, log=config.log_solver,
                                    ordenar=config.ordenar_mestre)
    with model:
        if config.ordenar_mestre:
            model.optimize(eliminar_subciclos_mestre)
        else:
            model.optimize()
        objetivo = model.ObjVal if model.SolCount else None
        selecionadas = [resultado.rotas[r] for r in y if y[r].X > 0.5] if model.SolCount else []
        ordem, custo_transicoes = None, None
        if model.SolCount and config.ordenar_mestre:
            ativos = [a for a, var in model._x_rotas.items() if var.X > 0.5]
            ordem = extrair_ordem(ativos, [r for r in y if y[r].X > 0.5])
            selecionadas = [resultado.rotas[r] for r in ordem]
            custo_transicoes = sum(model._custos_conexoes[a] for a in ativos)
        limite = model.ObjBound if model.IsMIP and model.Status in (GRB.OPTIMAL, GRB.TIME_LIMIT) else None
        gap = model.MIPGap if model.IsMIP and model.SolCount else None
        saida = ResultadoInteiro(resultado, model.Status, objetivo, selecionadas,
                                  limite, gap, perf_counter() - inicio, ordem, custo_transicoes)
    print(f'Mestre binário restrito | Status {saida.status} | Custo {saida.objetivo}')
    if saida.ordem is not None:
        print(f'Ordem das rotas: {saida.ordem} | Custo entre voos: {saida.custo_transicoes:.6f}')
    for rota in selecionadas:
        print(f'{rota.nos} | custo {rota.custo:.6f}')
    return saida
