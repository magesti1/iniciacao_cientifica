"""Motor de geração de colunas: sem estado global e com status explícitos."""
from contextlib import ExitStack
from dataclasses import dataclass, replace
from time import perf_counter
from gurobipy import GRB
from mestre import criar_mestre, adicionar_coluna, criar_mestre_binario, eliminar_subciclos_mestre
from ordenacao import extrair_ordem
from pricing import EPS, resolver_subproblema
from pricing_labeling import preparar_labeling, resolver_subproblema_labeling
from rotas import Rota


@dataclass(frozen=True)
class ConfiguracaoCG:
    balancear: bool = True
    sincronizar_voo: bool = True
    penalidade_cobertura: float = 500000
    tempo_mestre: float = 1800
    tempo_pricing: float = 120
    max_solucoes: int = 100
    max_iteracoes: int = 10000
    log_solver: bool = False
    solver_pricing: str = 'labeling'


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
    fluxo_caminhao: dict[tuple[int, int], float] | None = None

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


def _criar_mestre_cg(dados, config):
    if config.solver_pricing not in ('labeling', 'gurobi'):
        raise ValueError('O solver do pricing deve ser labeling ou gurobi.')
    if (config.penalidade_cobertura <= 0
            or min(config.tempo_mestre, config.tempo_pricing, config.max_iteracoes, config.max_solucoes) <= 0):
        raise ValueError('Penalidades, limites e quantidades devem ser positivos.')
    return criar_mestre(dados, balancear=config.balancear,
                        penalidade_cobertura=config.penalidade_cobertura,
                        limite_tempo=config.tempo_mestre, log=config.log_solver)


def _precificar(dados, config, cobertura, balanco, *, coletar_solucoes=False,
               executavel_labeling=None):
    pi = {i: restr.Pi for i, restr in cobertura.items()}
    sigma = {i: restr.Pi for i, restr in balanco.items()}
    if executavel_labeling is None:
        pricing = resolver_subproblema(
            dados, dados.custos_voo, pi, sigma, sincronizar_voo=config.sincronizar_voo,
            limite_tempo=config.tempo_pricing, max_solucoes=config.max_solucoes,
            log=config.log_solver, coletar_solucoes=coletar_solucoes)
    else:
        pricing = resolver_subproblema_labeling(executavel_labeling, dados, config, pi, sigma)
    return pricing, pi, sigma


def resolver_primeiro_pricing(dados, config=COM_BALANCO):
    """Executa o pricing de referência do Gurobi para a exportação de diagnóstico."""
    model, cobertura, balanco, _ = _criar_mestre_cg(dados, config)
    with model:
        model.optimize()
        if model.Status != GRB.OPTIMAL:
            raise RuntimeError(f'Mestre inicial sem solução ótima para obter duais (status {model.Status}).')
        return _precificar(dados, config, cobertura, balanco, coletar_solucoes=True)


def gerar_colunas(dados, config=COM_BALANCO):
    inicio = perf_counter()
    rotas, vars_y, vistas = [], [], set()
    valores, objetivo, artificiais = [], None, None
    convergiu = False
    motivo = 'Limite de iterações'
    model, cobertura, balanco, vars_art = _criar_mestre_cg(dados, config)
    with model, ExitStack() as recursos:
        executavel = (recursos.enter_context(preparar_labeling())
                      if config.solver_pricing == 'labeling' else None)
        limite_novas = 1 if executavel is not None else config.max_solucoes
        for iteracao in range(1, config.max_iteracoes + 1):
            model.optimize()
            if model.Status != GRB.OPTIMAL:
                motivo = f'Mestre LP não ótimo (status {model.Status})'
                objetivo, artificiais, valores = None, None, []
                break
            objetivo = model.ObjVal
            valores = [var.X for var in vars_y]
            artificiais = sum(var.X for var in vars_art)
            pricing, _, _ = _precificar(dados, config, cobertura, balanco,
                                        executavel_labeling=executavel)
            novas = [rota for rota in pricing.rotas if rota.nos not in vistas][:limite_novas]
            print(f'Iteração {iteracao:03d} | LP {objetivo:.6f} | '
                  f'Artificiais {artificiais:.6g} | RC {pricing.melhor_custo} | '
                  f'Novas {len(novas)} | Total {len(rotas)} | Pricing status {pricing.status}')
            if not novas:
                convergiu = pricing.sem_colunas_negativas
                if executavel is not None and pricing.status == GRB.TIME_LIMIT:
                    motivo = 'Labeling atingiu o limite de tempo sem nova coluna negativa'
                elif executavel is not None:
                    motivo = 'Labeling sem nova coluna negativa válida, sem prova de otimalidade'
                else:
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
        fluxo_caminhao = None
        if config.balancear and objetivo is not None:
            fluxo_caminhao = {arco: var.X for arco, var in model._x_caminhao.items()
                              if var.X > EPS}
    resultado = ResultadoCG(dados, config, rotas, valores, objetivo, artificiais,
                            iteracao, motivo, convergiu, perf_counter() - inicio, fluxo_caminhao)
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
    model, y = criar_mestre_binario(dados, resultado.rotas, limite_tempo=config.tempo_mestre,
                                    log=config.log_solver)
    with model:
        model.optimize(eliminar_subciclos_mestre)
        objetivo = model.ObjVal if model.SolCount else None
        selecionadas = [resultado.rotas[r] for r in y if y[r].X > 0.5] if model.SolCount else []
        ordem, custo_transicoes = None, None
        if model.SolCount:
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
