"""Funções independentes do solver para ordenar voos."""
from rotas import subtour

DEPOSITO = -1  # vértice fictício, não é uma posição física


def custos_conexoes(dados, rotas):
    """Custo do trator entre voos; início e fim livres, sem viagem ao depósito."""
    custos = {}
    for r, rota in enumerate(rotas):
        custos[DEPOSITO, r] = 0.0
        custos[r, DEPOSITO] = 0.0
        for s, proxima in enumerate(rotas):
            if r != s:
                custos[r, s] = dados.custo_trator(rota.fim, proxima.inicio)
    return custos


def ciclos_desconectados(arcos):
    sucessores = dict(arcos)
    return [s for s in subtour(sucessores, sucessores) if DEPOSITO not in s]


def extrair_ordem(arcos, selecionadas):
    sucessores = dict(arcos)
    selecionadas = set(selecionadas)
    ordem = []
    atual = sucessores.get(DEPOSITO)
    while atual != DEPOSITO:
        if atual not in selecionadas or atual in ordem:
            raise ValueError('Sequência de voos inválida.')
        ordem.append(atual)
        atual = sucessores.get(atual)
    if set(ordem) != selecionadas:
        raise ValueError('Existem voos desconectados do percurso principal.')
    return ordem
