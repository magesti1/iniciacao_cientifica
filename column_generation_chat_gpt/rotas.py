"""Representação e extração de rotas, sem dependência do solver."""
from dataclasses import dataclass
from collections import defaultdict


@dataclass(frozen=True)
class Rota:
    nos: tuple[int, ...]  # sem o depósito artificial
    custo: float

    @property
    def inicio(self):
        return self.nos[0]

    @property
    def fim(self):
        return self.nos[-1]

    def cobertura(self, i):
        return int(i in self.nos)

    def balanco(self, i):
        return int(self.inicio == i) - int(self.fim == i)

    def custo_reduzido(self, pi, sigma=None):
        sigma = sigma or {}
        return (self.custo - sum(pi.get(i, 0) for i in self.nos)
                - sigma.get(self.inicio, 0) + sigma.get(self.fim, 0))


def extrair_rota(arcos, deposito, custos, custo_total=None):
    """Consome todos os arcos selecionados; admite revisitas à rua.

    O modelo direto pode ter grau > 1 na rua. Hierholzer evita perder
    circuitos conectados ao trajeto principal nesse caso.
    """
    adj = defaultdict(list)
    arcos = list(arcos)
    for i, j in arcos:
        adj[i].append(j)
    if not arcos:
        raise ValueError('Não há arcos na rota.')
    pilha, caminho = [deposito], []
    while pilha:
        i = pilha[-1]
        if adj[i]:
            pilha.append(adj[i].pop())
        else:
            caminho.append(pilha.pop())
    caminho.reverse()
    if (len(caminho) != len(arcos) + 1 or caminho[-1] != deposito
            or any(adj.values()) or deposito in caminho[1:-1]):
        raise ValueError('Arcos não formam um único circuito pelo depósito.')
    if sorted(zip(caminho, caminho[1:])) != sorted(arcos):
        raise ValueError('Arcos sem conservação de fluxo.')
    custo = sum(custos[i, j] for i, j in arcos) if custo_total is None else custo_total 
    return Rota(tuple(caminho[1:-1]), custo)


def subtour(successor_map, nodes):
    """Encontra ciclos de um grafo com no máximo um sucessor por nó."""
    pendentes = set(nodes)
    ciclos = []
    while pendentes:
        inicio = next(iter(pendentes))
        caminho, pos = [], {}
        atual = inicio
        while atual in pendentes:
            pendentes.remove(atual)
            pos[atual] = len(caminho)
            caminho.append(atual)
            atual = successor_map.get(atual)
        if atual in pos:
            ciclos.append(caminho[pos[atual]:])
    return ciclos


def ordenar_rotas_balanceadas(rotas):
    """Separa circuitos de voos em cada componente do grafo de encontros.

    Não inventa deslocamentos do caminhão entre componentes desconexas.
    Retorna None quando o balanço não é satisfeito.
    """
    adj = defaultdict(list)
    balanco = defaultdict(int)
    for rota in rotas:
        adj[rota.inicio].append(rota)
        balanco[rota.inicio] += 1
        balanco[rota.fim] -= 1
    if any(balanco.values()):
        return None
    circuitos = []
    for inicio in list(adj):
        while adj[inicio]:
            pilha, percurso = [(inicio, None)], []
            while pilha:
                no, chegada = pilha[-1]
                if adj[no]:
                    rota = adj[no].pop()
                    pilha.append((rota.fim, rota))
                else:
                    pilha.pop()
                    if chegada is not None:
                        percurso.append(chegada)
            circuitos.append(list(reversed(percurso)))
    return circuitos
