"""Ponto de entrada: escolha o método e informe uma ou várias instâncias."""
import argparse
from dataclasses import replace
from pathlib import Path
from dados_problema import DadosProblema
from resultados import pasta_experimento


def executar(dados, args):
    if args.metodo in ('cg', 'cg-sem-balanco', 'cg-sem-sync'):
        from geracao_colunas import (COM_BALANCO, SEM_BALANCO, gerar_colunas,
                                     resolver_mestre_binario, resolver_primeiro_pricing)
        from resultados import exportar_cg, exportar_pricing_csv
        config = COM_BALANCO if args.metodo == 'cg' else SEM_BALANCO
        if args.metodo == 'cg-sem-sync':
            config = replace(config, sincronizar_voo=False)
        alteracoes = {'log_solver': args.log_solver, 'solver_pricing': args.solver_pricing}
        for argumento, campo in [('penalidade', 'penalidade_cobertura'),
                                  ('tempo_mestre', 'tempo_mestre'), ('tempo_pricing', 'tempo_pricing'),
                                  ('max_iteracoes', 'max_iteracoes'), ('pool', 'max_solucoes')]:
            valor = getattr(args, argumento)
            if valor is not None:
                alteracoes[campo] = valor
        config = replace(config, **alteracoes)
        if args.exportar_pricing:
            pricing, pi, sigma = resolver_primeiro_pricing(dados, config)
            pasta = pasta_experimento(args.saida, dados, f'{args.metodo}-pricing')
            caminho = pasta / 'pricing.csv'
            exportar_pricing_csv(dados, config, pi, sigma, caminho, pricing=pricing)
            print(f'Pricing: {len(pricing.solucoes)} solução(ões) no pool, status {pricing.status}')
            print(f'CSV: {caminho.resolve()}')
            return
        resultado = gerar_colunas(dados, config)
        inteiro = resolver_mestre_binario(dados, resultado)
        exportar_cg(dados, inteiro, args.saida, metodo=args.metodo)
    elif args.metodo == 'direto':
        from gurobi_model import runModel
        from resultados import exportar_direto
        pasta = pasta_experimento(args.saida, dados, 'direto')
        start = pasta / 'solucao_inicial.sol'
        if not args.sem_mip_start:
            dados.firstSolution = True
            model, x = runModel(dados, arquivo_start=start, limite_tempo=args.tempo_inicial, log=args.log_solver, depot_estrito=args.depot_estrito)
            model.dispose()
        dados.firstSolution = False
        model, x = runModel(dados, arquivo_start=start if not args.sem_mip_start else None,
                            limite_tempo=args.tempo_mestre, log=args.log_solver, depot_estrito=args.depot_estrito)
        with model:
            exportar_direto(dados, model, x, pasta)
        print(f'Resultados: {pasta.resolve()}')
    else:
        from generateRoutes import geraRotas
        from resultados import desenhar_rotas
        pasta = pasta_experimento(args.saida, dados, 'enumerar')
        rotas = geraRotas(dados, max_solucoes=args.pool or 2000, limite_tempo=args.tempo_mestre,
                          log=args.log_solver)
        linhas = [f'Rotas únicas: {len(rotas)}', 'Depósito virtual ligado ao campo; sem escolha de encontros na rua.']
        linhas.extend(f'{k}: {r.nos} | custo {r.custo:.6f}' for k, r in enumerate(rotas))
        (pasta / 'resultado.txt').write_text('\n'.join(linhas) + '\n', encoding='utf-8')
        if rotas:
            desenhar_rotas(dados, rotas, pasta / 'rotas.png', 'Rotas enumeradas (não são uma solução selecionada)', encontros=False)
        print(f'Resultados: {pasta.resolve()}')


def criar_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--metodo', choices=['cg', 'cg-sem-balanco', 'cg-sem-sync', 'direto', 'enumerar'], default='cg')
    parser.add_argument('--instancia', nargs=4, type=int, metavar=('LARGURA', 'ALTURA', 'K', 'DISTANCIA'))
    parser.add_argument('--max-voos', type=int, help='Limite de arcos/visitas; por padrão usa o quarto número.')
    parser.add_argument('--modo', choices=['distancia', 'tempo'], default='tempo')
    parser.add_argument('--velocidade-drone', type=float, default=330, help='m/min')
    parser.add_argument('--velocidade-trator', type=float, default=150, help='m/min')
    parser.add_argument('--tempo-maximo-voo', type=float, default=60, help='min')
    parser.add_argument('--escala-grid', type=float, default=1000, help='metros por célula')
    parser.add_argument('--alpha', type=float, default=2)
    parser.add_argument('--recarga', type=float, default=1)
    parser.add_argument('--geometria-corrigida', action='store_true')
    parser.add_argument('--saida', type=Path, default=Path('solutions'))
    parser.add_argument('--penalidade', type=float)
    parser.add_argument('--tempo-mestre', type=float)
    parser.add_argument('--tempo-pricing', type=float)
    parser.add_argument('--tempo-inicial', type=float)
    parser.add_argument('--max-iteracoes', type=int)
    parser.add_argument('--pool', type=int)
    parser.add_argument('--solver-pricing', choices=['labeling', 'gurobi'], default='labeling',
                        help='Solver do subproblema durante a geração de colunas.')
    parser.add_argument('--exportar-pricing', action='store_true',
                        help='Exporta a matriz e as soluções do primeiro pricing de referência (Gurobi).')
    parser.add_argument('--sem-mip-start', action='store_true')
    parser.add_argument('--depot-estrito', action='store_true', help='No modelo direto, proíbe arcos entre O e campo.')
    parser.add_argument('--log-solver', action='store_true')
    return parser


def main():
    parser = criar_parser()
    args = parser.parse_args()
    if args.exportar_pricing and args.metodo in ('direto', 'enumerar'):
        parser.error('--exportar-pricing requer cg, cg-sem-balanco ou cg-sem-sync.')

    def rodar(numeros):
        dados = DadosProblema(*numeros, alpha=args.alpha, T_c=args.recarga,
                              maxVoos=args.max_voos, geometria_corrigida=args.geometria_corrigida,
                              modo=args.modo, velocidadeDrone=args.velocidade_drone,
                              velocidadeTrator=args.velocidade_trator,
                              tempoMaximoDeVoo=args.tempo_maximo_voo, escalaGrid=args.escala_grid)
        executar(dados, args)

    if args.instancia:
        rodar(args.instancia)
        return
    print('Informe largura altura K distancia (0 0 para encerrar).')
    while True:
        try:
            linha = input('> ').split()
        except EOFError:
            break
        if not linha:
            continue
        try:
            numeros = [int(n) for n in linha]
            if numeros[:2] == [0, 0]:
                break
            if len(numeros) != 4:
                raise ValueError('Informe quatro números.')
            rodar(numeros)
        except ValueError as erro:
            print(f'Entrada inválida: {erro}')


if __name__ == '__main__':
    main()
