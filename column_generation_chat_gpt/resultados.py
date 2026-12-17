"""Relatórios e imagens comuns a todos os métodos; não desenha o depósito fictício."""
import csv
from collections import deque
from datetime import datetime
from math import hypot
from pathlib import Path
from textwrap import wrap
from dados_problema import getCoords, isHorizontal, isVertical


def exportar_pricing_csv(dados, config, pi, sigma, caminho, *, pricing=None):
    """Grava a matriz em formato longo e, quando fornecidas, as soluções."""
    from pricing import ajustes_duais_arcos

    O = dados.depot
    ruas = set(dados.R)
    custos = dados.custos_voo
    ajustes = ajustes_duais_arcos(dados, pi, sigma)
    campos = ('tipo', 'chave', 'valor', 'origem', 'destino', 'permitido',
              'custo_voo', 'ajuste_dual', 'custo_reduzido', 'custo_trator',
              'custo_operacao', 'objetivo_solver', 'rota')
    metadados = {
        'iteracao': 1,
        'modo': dados.modo,
        'unidade': dados.unidade,
        'deposito': O,
        'limite_voo': dados.limite_voo,
        'sincronizar_voo': int(config.sincronizar_voo),
        'proibir_arcos_opostos': int(dados.modo == 'distancia'),
    }
    solucoes = []
    if pricing is not None:
        solucoes = pricing.solucoes
        metadados.update(status_pricing=pricing.status,
                         melhor_objetivo_solver=pricing.melhor_custo,
                         limite_inferior_pricing=pricing.limite_inferior,
                         numero_solucoes=len(solucoes))
    with Path(caminho).open('w', encoding='utf-8', newline='') as arquivo:
        writer = csv.DictWriter(arquivo, fieldnames=campos)
        writer.writeheader()
        for chave, valor in metadados.items():
            writer.writerow(dict(tipo='info', chave=chave, valor=valor))
        for i in dados.nodes:
            for j in dados.nodes:
                if i == j:
                    continue
                permitido = (i != O or j in ruas) and (j != O or i in ruas)
                custo_voo = custos[i, j]
                ajuste_dual = ajustes.get((i, j), 0)
                custo_trator = dados.custo_trator(i, j) if i in ruas and j in ruas else None
                writer.writerow(dict(tipo='arco', origem=i, destino=j, permitido=int(permitido),
                                     custo_voo=custo_voo, ajuste_dual=ajuste_dual,
                                     custo_reduzido=custo_voo + ajuste_dual,
                                     custo_trator=custo_trator))
        for k, (rota, objetivo_solver) in enumerate(solucoes, 1):
            writer.writerow(dict(tipo='solucao', chave=k, origem=rota.inicio, destino=rota.fim,
                                 custo_voo=sum(custos[i, j] for i, j in zip(rota.nos, rota.nos[1:])),
                                 custo_trator=dados.custo_trator(rota.inicio, rota.fim),
                                 custo_operacao=rota.custo, objetivo_solver=objetivo_solver,
                                 custo_reduzido=rota.custo_reduzido(pi, sigma),
                                 rota=' '.join(map(str, (O, *rota.nos, O)))))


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


def _vizinhos_da_rua(dados):
    vizinhos = {no: [] for no in dados.R}
    for no in vizinhos:
        linha, coluna = getCoords(no, dados.largura)
        proximos = []
        if coluna + 1 < dados.largura and isHorizontal(no, dados.largura, dados.altura):
            proximos.append(no + 1)
        if linha + 1 < dados.altura and isVertical(no, dados.largura):
            proximos.append(no + dados.largura)
        for proximo in proximos:
            vizinhos[no].append(proximo)
            vizinhos[proximo].append(no)
    return vizinhos


def _caminho_na_rua(vizinhos, inicio, fim):
    """Reconstrói um caminho mínimo na grade física entre os encontros."""
    fila = deque([inicio])
    anterior = {inicio: None}
    while fim not in anterior and fila:
        atual = fila.popleft()
        for vizinho in vizinhos[atual]:
            if vizinho not in anterior:
                anterior[vizinho] = atual
                fila.append(vizinho)
    caminho = [fim]
    while caminho[-1] != inicio:
        caminho.append(anterior[caminho[-1]])
    return caminho[::-1]


def _trechos_retos(arcos):
    """Agrupa ruas consecutivas usadas no mesmo sentido de circulação."""
    sentidos = {}
    for i, j in {tuple(sorted(arco)) for arco in arcos}:
        sentidos[i, j] = ((i, j) in arcos, (j, i) in arcos)
    for (i, j), sentido in sorted(sentidos.items()):
        passo = j - i
        if sentidos.get((i - passo, i)) == sentido:
            continue
        fim = j
        while sentidos.get((fim, fim + passo)) == sentido:
            fim += passo
        ida, volta = sentido
        if ida:
            yield i, fim
        if volta:
            yield fim, i


def _intersecao(a, b, c, d):
    """Detecta cruzamentos e sobreposições, exceto encontros pelas pontas."""
    def lado(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    for eixo in (0, 1):
        if (max(a[eixo], b[eixo]) < min(c[eixo], d[eixo])
                or max(c[eixo], d[eixo]) < min(a[eixo], b[eixo])):
            return False
    ac, ad = lado(a, b, c), lado(a, b, d)
    ca, cb = lado(c, d, a), lado(c, d, b)
    if ac == ad == ca == cb == 0:
        return any(min(max(a[e], b[e]), max(c[e], d[e]))
                   > max(min(a[e], b[e]), min(c[e], d[e])) for e in (0, 1))
    return ac * ad < 0 and ca * cb < 0


def _curvaturas(segmentos):
    conflitos = [set() for _ in segmentos]
    for i, (a, b) in enumerate(segmentos):
        for j in range(i):
            if _intersecao(a, b, *segmentos[j]):
                conflitos[i].add(j)
                conflitos[j].add(i)
    faixas = []
    for i, vizinhos in enumerate(conflitos):
        usadas = {faixas[j] for j in vizinhos if j < i}
        faixa = 1
        while faixa in usadas:
            faixa = -faixa if faixa > 0 else 1 - faixa
        faixas.append(faixa if vizinhos else 0)
    return faixas


def desenhar_rotas(dados, rotas, caminho, titulo, *, encontros=True, voos_ordenados=False,
                   incluir_recarga=False):
    """Mostra os voos e os deslocamentos do caminhão pela malha viária."""
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib import colormaps
    from matplotlib.lines import Line2D
    from matplotlib.patheffects import withStroke
    from matplotlib.patches import FancyArrowPatch, PathPatch
    from matplotlib.path import Path as CaminhoGrafico
    from matplotlib.transforms import offset_copy
    vizinhos = _vizinhos_da_rua(dados)
    roteiro = []
    if encontros:
        for k, rota in enumerate(rotas, 1):
            percurso = _caminho_na_rua(vizinhos, rota.inicio, rota.fim)
            roteiro.append((f'Durante voo {k} · sem drone', percurso, False, rota.custo))
            if voos_ordenados and k < len(rotas):
                proximo_inicio = rotas[k].inicio
                percurso = _caminho_na_rua(vizinhos, rota.fim, proximo_inicio)
                custo = dados.custo_trator(rota.fim, proximo_inicio)
                if incluir_recarga:
                    custo = max(custo, dados.T_c)
                roteiro.append((f'Após voo {k} · com drone', percurso, True, custo))
    unidade = 'min' if dados.modo == 'tempo' else 'un. grade'
    linhas_roteiro = [
        (f'{etapa} · ' + f'{custo:.2f}'.replace('.', ',') + f' {unidade}',
         wrap(' → '.join(map(str, percurso)), width=39)
         if len(percurso) > 1 else [f'Parado no ponto {percurso[0]}'], com_drone)
        for etapa, percurso, com_drone, custo in roteiro
    ]
    altura_roteiro = sum(20 + 14 * len(linhas) for _, linhas, _ in linhas_roteiro)
    fig = Figure(figsize=(11.5, max(8, (altura_roteiro + 190) / 72)), layout='constrained')
    FigureCanvasAgg(fig)
    ax, painel = fig.subplots(ncols=2, gridspec_kw={'width_ratios': [2.25, 1]})
    painel.set_axis_off()
    posicoes = {i: getCoords(i, dados.largura)[::-1] for i in range(dados.totalPontos)}
    for i, adjacentes in vizinhos.items():
        for j in adjacentes:
            if i < j:
                ax.plot(*zip(posicoes[i], posicoes[j]), color='#dedede', lw=1.2, zorder=0)
    for grupo, cor, marcador, legenda in [(dados.R, 'black', 'o', 'Estrada (R)'),
                                          (dados.V, '#2563a6', 's', 'Campo (V)')]:
        coords = [getCoords(i, dados.largura) for i in grupo]
        ax.scatter([c for l, c in coords], [l for l, c in coords], c=cor,
                   marker=marcador, s=30, alpha=.6, label=legenda)
    for i in range(dados.totalPontos):
        l, c = getCoords(i, dados.largura)
        ax.text(c + .08, l + .08, str(i), fontsize=7)
    cores = colormaps['tab20']
    arcos_voo = []
    for k, rota in enumerate(rotas):
        cor = cores(k % 20)
        for i, j in zip(rota.nos, rota.nos[1:]):
            if i != j:
                arcos_voo.append((i, j, cor, '--' if i in vizinhos and j in vizinhos else '-'))
        for no, marcador in ([(rota.inicio, '^'), (rota.fim, 'v')] if encontros else []):
            l, c = getCoords(no, dados.largura)
            ax.scatter(c, l, marker=marcador, s=65, facecolors='none', edgecolors=[cor])
    if encontros:
        ax.scatter([], [], marker='^', facecolors='none', edgecolors='gray', label='Lançamento')
        ax.scatter([], [], marker='v', facecolors='none', edgecolors='gray', label='Recolhimento')
    legenda_caminhao = []
    arcos_caminhao = []
    cores_caminhao = {False: '#087ebe', True: '#a3265b'}
    for com_drone, cor in cores_caminhao.items():
        estilo = '-' if com_drone else '--'
        legenda = 'Caminhão com drone' if com_drone else 'Caminhão sem drone'
        arcos = set()
        for _, percurso, a_bordo, _ in roteiro:
            if a_bordo == com_drone:
                arcos.update(zip(percurso, percurso[1:]))
        if not arcos:
            continue
        arcos_caminhao.extend((i, j, cor, estilo) for i, j in _trechos_retos(arcos))
        legenda_caminhao.append(Line2D([], [], color=cor, linestyle=estilo, lw=2.4,
                                       label=legenda))
    arcos = arcos_voo + arcos_caminhao
    segmentos = [(posicoes[i], posicoes[j]) for i, j, *_ in arcos]
    faixas = _curvaturas(segmentos) if encontros else [0] * len(segmentos)
    for k, ((i, j, cor, estilo), (a, b), faixa) in enumerate(zip(arcos, segmentos, faixas)):
        dx, dy = b[0] - a[0], b[1] - a[1]
        comprimento = hypot(dx, dy)
        # A normal usa a mesma orientação para um arco e seu inverso.
        desvio = (0.24 + 0.12 * (abs(faixa) - 1)) if faixa else 0
        desvio *= (1 if (faixa > 0) == (i < j) else -1) / comprimento
        meio = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        controle = (meio[0] - dy * desvio, meio[1] + dx * desvio)
        curva = CaminhoGrafico([a, controle, b],
                                [CaminhoGrafico.MOVETO, CaminhoGrafico.CURVE3, CaminhoGrafico.CURVE3])
        if k < len(arcos_voo):
            ax.add_patch(FancyArrowPatch(path=curva, arrowstyle='->', mutation_scale=13,
                                         color=cor, lw=1.8, alpha=.85, linestyle=estilo))
            continue
        ax.add_patch(PathPatch(curva, fill=False, edgecolor=cor, linestyle=estilo, lw=2.4, zorder=3))
        if faixa:
            # A seta fica depois do meio no sentido da viagem, separando ida e volta.
            t = .65
            centro = tuple((1 - t)**2 * p + 2 * t * (1 - t) * q + t**2 * r
                           for p, q, r in zip(a, controle, b))
            dx, dy = (2 * ((1 - t) * (q - p) + t * (r - q))
                      for p, q, r in zip(a, controle, b))
        else:
            # Posiciona a seta entre dois pontos da rua.
            posicao = (int(comprimento / 2) + .5) / comprimento
            centro = (a[0] + posicao * dx, a[1] + posicao * dy)
        norma = hypot(dx, dy)
        # As linhas da grade crescem para baixo, mas os pontos da tela crescem para cima.
        dx, dy = 8 * dx / norma, -8 * dy / norma
        ax.annotate('', xy=centro, xytext=centro,
                    xycoords=offset_copy(ax.transData, fig, x=dx, y=dy, units='points'),
                    textcoords=offset_copy(ax.transData, fig, x=-dx, y=-dy, units='points'),
                    arrowprops=dict(arrowstyle='-|>', color=cor, lw=1.8, mutation_scale=16,
                                    path_effects=[withStroke(linewidth=3.8, foreground='white')],
                                    shrinkA=0, shrinkB=0),
                    zorder=4)
    ax.set(title=titulo, xlabel='Coluna', ylabel='Linha', aspect='equal')
    ax.invert_yaxis()
    ax.grid(alpha=.2, linestyle=':')
    itens, _ = ax.get_legend_handles_labels()
    itens.append(Line2D([], [], color='gray', lw=1.8, label='Voos do drone (cores variadas)'))
    painel.legend(handles=itens + legenda_caminhao, loc='upper left', borderaxespad=0, fontsize=9)
    if linhas_roteiro:
        y = -(22 + 14 * (len(itens) + len(legenda_caminhao)))
        titulo_roteiro = 'Roteiro do caminhão' if voos_ordenados else 'Caminhão por voo'
        painel.annotate(titulo_roteiro, (0, 1), xycoords='axes fraction', xytext=(0, y),
                        textcoords='offset points', fontsize=12, fontweight='bold', va='top')
        y -= 21
        for etapa, linhas, com_drone in linhas_roteiro:
            painel.annotate(etapa, (0, 1), xycoords='axes fraction', xytext=(0, y),
                            textcoords='offset points', color=cores_caminhao[com_drone],
                            fontsize=9, fontweight='bold', va='top')
            y -= 13
            for linha in linhas:
                painel.annotate(linha, (0, 1), xycoords='axes fraction', xytext=(0, y),
                                textcoords='offset points', fontsize=9, va='top')
                y -= 14
            y -= 7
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
        desenhar_rotas(dados, rotas, pasta / 'rotas.png', 'Modelo direto — drone e caminhão',
                       voos_ordenados=True, incluir_recarga=True)
    return pasta


def exportar_cg(dados, inteiro, base, *, metodo):
    pasta = pasta_experimento(base, dados, metodo)
    cg = inteiro.cg
    linhas = _cabecalho(dados, metodo)
    linhas += [f'Balanço no mestre: {cg.config.balancear}',
               f'Sincronização durante voo: {cg.config.sincronizar_voo}',
               f'Solver do pricing: {cg.config.solver_pricing}',
               f'Penalidade de cobertura: {cg.config.penalidade_cobertura}',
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
               'K e recarga não são impostos pelo mestre de CG.']
    if cg.fluxo_caminhao is not None:
        linhas.append('\nARCOS X DO MESTRE RELAXADO (valores positivos)')
        for (i, j), valor in sorted(cg.fluxo_caminhao.items()):
            origem = 'O' if i == dados.depot else str(i)
            destino = 'O' if j == dados.depot else str(j)
            linhas.append(f'X[{origem},{destino}] = {valor:.12g}')
    if inteiro.objetivo is not None:
        linhas += _detalhar_rotas(dados, inteiro.selecionadas)
        if inteiro.ordem is not None:
            linhas.append(f'Ordem das colunas (índices a partir de zero): {inteiro.ordem}')
            linhas.append(f'Custo entre voos: {inteiro.custo_transicoes:.6f} {dados.unidade}')
            for r, s in zip(inteiro.selecionadas, inteiro.selecionadas[1:]):
                linhas.append(f'Transição {r.fim} -> {s.inicio}: {dados.custo_trator(r.fim, s.inicio):.6f}')
            linhas.append('Início e fim livres; depósito fictício tem custo zero.')
        desenhar_rotas(dados, inteiro.selecionadas, pasta / 'rotas.png',
                       'Geração de colunas — drone e caminhão',
                       voos_ordenados=inteiro.ordem is not None)
    else:
        linhas.append('Nenhuma solução inteira encontrada no conjunto restrito de colunas.')
    (pasta / 'resultado.txt').write_text('\n'.join(linhas) + '\n', encoding='utf-8')
    print(f'Resultados: {pasta.resolve()}')
    return pasta
