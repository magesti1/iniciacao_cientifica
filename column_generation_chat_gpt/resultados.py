"""Relatórios e imagens comuns a todos os métodos; não desenha o depósito fictício."""
from datetime import datetime
from pathlib import Path
from rotas import ordenar_rotas_balanceadas
from dados_problema import getCoords


def pasta_experimento(base, dados, metodo):
    identificador = (f'{dados.largura}x{dados.altura}_k{dados.totalRotas}'
                     f'_{dados.modo}_{dados.limite_voo}')
    pasta = Path(base) / metodo / identificador / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    pasta.mkdir(parents=True, exist_ok=False)
    return pasta


def _cabecalho(dados, metodo):
    return [f'Método: {metodo}', f'Modo: {dados.modo} | Unidade: {dados.unidade}',
            f'Distância máxima CG: {dados.maxDistancia}',
            f'Velocidades (m/min): drone={dados.velocidadeDrone}, trator={dados.velocidadeTrator} | escala (m): {dados.escalaGrid}', f'Grade: {dados.largura} x {dados.altura}',
            f'Pontos do campo: {len(dados.V)} | Pontos de estrada: {len(dados.R)}',
            f'Número de voos informado (K): {dados.totalRotas}',
            f'Limite de arcos/visitas (maxVoos): {dados.maxVoos}',
            f'Limite de tempo (tempoMaximoDeVoo): {dados.tempoMaximoDeVoo}',
            f'Alpha: {dados.alpha} | T_c: {dados.T_c}',
            f'Geometria corrigida: {dados.geometria_corrigida}']


def _detalhar_rotas(dados, rotas):
    cobertos = set()
    linhas = ['\nROTAS (O = depósito artificial, não é uma coordenada física)']
    for k, rota in enumerate(rotas, 1):
        cobertos.update(rota.nos)
        sequencia = ' -> '.join(map(str, rota.nos))
        linhas.append(f'Voo {k}: O -> {sequencia} -> O | custo {rota.custo:.6f}')
    faltam = set(dados.V) - cobertos
    linhas.append(f'Cobertura: {len(dados.V) - len(faltam)}/{len(dados.V)}')
    linhas.append(f'Custo das operações: {sum(r.custo for r in rotas):.6f}')
    if faltam:
        linhas.append(f'Pontos não cobertos: {sorted(faltam)}')
    return linhas


def desenhar_rotas(dados, rotas, caminho, titulo, *, encontros=True):
    """Mostra os arcos dos voos; não inventa uma trajetória do caminhão."""
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib import colormaps
    fig = Figure(figsize=(10, 8), layout='constrained')
    FigureCanvasAgg(fig)
    ax = fig.add_subplot()
    for grupo, cor, marcador, legenda in [(dados.R, 'black', 'o', 'Estrada (R)'),
                                          (dados.V, '#2563a6', 's', 'Campo (V)')]:
        coords = [getCoords(i, dados.largura) for i in grupo]
        ax.scatter([c for l, c in coords], [l for l, c in coords], c=cor,
                   marker=marcador, s=30, alpha=.6, label=legenda)
    for i in range(dados.totalPontos):
        l, c = getCoords(i, dados.largura)
        ax.text(c + .08, l + .08, str(i), fontsize=7)
    cores = colormaps['tab20']
    for k, rota in enumerate(rotas):
        cor = cores(k % 20)
        for i, j in zip(rota.nos, rota.nos[1:]):
            li, ci = getCoords(i, dados.largura)
            lj, cj = getCoords(j, dados.largura)
            ax.annotate('', xy=(cj, lj), xytext=(ci, li),
                        arrowprops=dict(arrowstyle='->', color=cor, lw=1.8, alpha=.85,
                                        linestyle='--' if i in dados.R and j in dados.R else '-'))
        for no, marcador in ([(rota.inicio, '^'), (rota.fim, 'v')] if encontros else []):
            l, c = getCoords(no, dados.largura)
            ax.scatter(c, l, marker=marcador, s=65, facecolors='none', edgecolors=[cor])
    if encontros:
        ax.scatter([], [], marker='^', facecolors='none', edgecolors='gray', label='Lançamento')
        ax.scatter([], [], marker='v', facecolors='none', edgecolors='gray', label='Recolhimento')
    ax.set(title=titulo, xlabel='Coluna', ylabel='Linha', aspect='equal')
    ax.invert_yaxis()
    ax.grid(alpha=.2, linestyle=':')
    ax.legend(loc='upper left', bbox_to_anchor=(1, 1))
    fig.savefig(caminho, dpi=200, bbox_inches='tight')


def exportar_direto(dados, model, x, pasta, *, texto=True, imagem=True):
    from gurobi_model import extrair_rotas_direto
    pasta = Path(pasta)
    pasta.mkdir(parents=True, exist_ok=True)
    linhas = _cabecalho(dados, 'modelo direto')
    linhas += [f'Status Gurobi: {model.Status}', f'Tempo: {model.Runtime:.3f} s',
               f'Depósito estrito: {getattr(model, "_depot_estrito", False)}']
    rotas = []
    if model.SolCount:
        linhas += [f'Objetivo (voos + transições): {model.ObjVal:.6f}',
                   f'Limite inferior: {model.ObjBound:.6f}', f'Gap: {model.MIPGap:.6%}']
        try:
            rotas = extrair_rotas_direto(dados, model, x)
            if any(r.inicio not in dados.R or r.fim not in dados.R for r in rotas):
                raise ValueError('Lançamento ou recolhimento fora da rua.')
        except ValueError as erro:
            linhas.append(f'ATENÇÃO: solução não representável como voos físicos: {erro}')
            linhas.append('Confira os arcos abaixo ou utilize --depot-estrito.')
            linhas.extend(str(a) for a, v in x.items() if v.X > 0.5)
            rotas = []
        else:
            linhas += _detalhar_rotas(dados, rotas)
    else:
        linhas.append('Nenhuma solução viável encontrada pelo solver.')
    if texto:
        (pasta / 'resultado.txt').write_text('\n'.join(linhas) + '\n', encoding='utf-8')
    if imagem and rotas:
        desenhar_rotas(dados, rotas, pasta / 'rotas.png', 'Modelo direto — arcos dos voos')
    return pasta


def exportar_cg(dados, inteiro, base, *, metodo):
    pasta = pasta_experimento(base, dados, metodo)
    cg = inteiro.cg
    linhas = _cabecalho(dados, metodo)
    linhas += [f'Balanço no mestre: {cg.config.balancear}',
               f'Sincronização durante voo: {cg.config.sincronizar_voo}',
               f'Penalidade de cobertura: {cg.config.penalidade_cobertura}',
               f'Penalidade de balanço: {cg.config.penalidade_balanco}',
               f'Iterações: {cg.iteracoes}', f'Colunas únicas: {len(cg.rotas)}',
               f'Tempo CG: {cg.tempo:.3f} s', f'Encerramento CG: {cg.motivo}',
               f'Objetivo LP penalizado: {cg.objetivo}', f'Artificiais: {cg.artificiais}',
               f'Relaxação sem artificiais certificada (tolerância numérica): {cg.relaxacao_original_certificada}',
               f'Status mestre binário: {inteiro.status}',
               f'Tempo mestre binário: {inteiro.tempo:.3f} s',
               f'Objetivo inteiro restrito: {inteiro.objetivo}',
               f'Limite inferior do mestre restrito: {inteiro.limite}',
               f'Gap do mestre restrito: {inteiro.gap}',
               'O mestre binário usa somente as colunas geradas; não é Branch-and-Price.',
               'K e recarga não são impostos pelo mestre de CG.',
               f'Ordenação no mestre binário: {cg.config.ordenar_mestre}']
    if inteiro.objetivo is not None:
        linhas += _detalhar_rotas(dados, inteiro.selecionadas)
        if inteiro.ordem is not None:
            linhas.append(f'Ordem das colunas (índices a partir de zero): {inteiro.ordem}')
            linhas.append(f'Custo entre voos: {inteiro.custo_transicoes:.6f} {dados.unidade}')
            for r, s in zip(inteiro.selecionadas, inteiro.selecionadas[1:]):
                linhas.append(f'Transição {r.fim} -> {s.inicio}: {dados.custo_trator(r.fim, s.inicio):.6f}')
            linhas.append('Início e fim livres; depósito fictício tem custo zero.')
        elif cg.config.balancear:
            circuitos = ordenar_rotas_balanceadas(inteiro.selecionadas)
            if circuitos is not None:
                linhas.append(f'Circuitos de encontros: {len(circuitos)}')
                for k, circuito in enumerate(circuitos, 1):
                    linhas.append(f'Circuito {k}: ' + ' -> '.join(map(str, [r.inicio for r in circuito] + [circuito[-1].fim])))
                if len(circuitos) > 1:
                    linhas.append('ATENÇÃO: circuitos desconexos; transições adicionais do caminhão não foram modeladas.')
        desenhar_rotas(dados, inteiro.selecionadas, pasta / 'rotas.png', 'Geração de colunas — arcos selecionados')
    else:
        linhas.append('Nenhuma solução inteira encontrada no conjunto restrito de colunas.')
    (pasta / 'resultado.txt').write_text('\n'.join(linhas) + '\n', encoding='utf-8')
    print(f'Resultados: {pasta.resolve()}')
    return pasta
