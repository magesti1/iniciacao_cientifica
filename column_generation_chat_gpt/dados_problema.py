"""Dados e geometria da instância, independentes do Gurobi."""
from math import hypot


def getCoords(n, largura):
    return divmod(n, largura)


def isVertical(n, largura):
    return n % largura in (0, largura // 2, largura - 1)


def isHorizontal(n, largura, altura):
    return n // largura in (0, altura - 1)


def isRua(n, largura, altura):
    return 0 <= n < largura * altura and (
        isVertical(n, largura) or isHorizontal(n, largura, altura)
    )


class DadosProblema:
    """Uma instância. K indexa os voos sucessivos de um único drone.

    maxDistancia / tempoMaximoDeVoo: orçamentos usados na geração de colunas.
    maxVoos: limite de arcos no modelo direto e de visitas no gerador
    enumerativo, conforme as respectivas formulações originais.
    """

    def __init__(self, larguraGrid, alturaGrid, totalRotas, maxDistancia,
                 firstSolution=True, alpha=2, T_c=1, *, maxVoos=None,
                 geometria_corrigida=False, velocidadeDrone=330,
                 velocidadeTrator=150, tempoMaximoDeVoo=60,
                 escalaGrid=1000, modo="tempo"):
        if modo not in ("distancia", "tempo"):
            raise ValueError("Modo deve ser distancia ou tempo.")
        self.modo = modo
        if min(larguraGrid, alturaGrid, totalRotas) < 1:
            raise ValueError('Largura, altura e número de rotas devem ser positivos.')
        if maxDistancia <= 0 or alpha < 0 or T_c < 0:
            raise ValueError('Distância deve ser positiva; alpha e T_c não negativos.')
        if min(velocidadeDrone, velocidadeTrator, tempoMaximoDeVoo, escalaGrid) <= 0:
            raise ValueError('Velocidades, tempo máximo e escala devem ser positivos.')

        self.largura = larguraGrid
        self.altura = alturaGrid
        self.totalRotas = totalRotas
        self.maxDistancia = maxDistancia
        self.maxVoos = int(maxDistancia) if maxVoos is None else maxVoos
        if not isinstance(self.maxVoos, int) or self.maxVoos < 1:
            raise ValueError('maxVoos deve ser um inteiro positivo.')

        self.firstSolution = firstSolution
        self.alpha = alpha
        self.T_c = T_c
        self.geometria_corrigida = geometria_corrigida

        # Parâmetros de velocidade, tempo e escala (1000 m = 1 km)
        self.escalaGrid = escalaGrid              # 1000 m entre pontos adjacentes
        self.velocidadeDrone = velocidadeDrone    # 330 m/min
        self.velocidadeTrator = velocidadeTrator  # 150 m/min
        self.tempoMaximoDeVoo = tempoMaximoDeVoo  # 60 min

        self.K = range(totalRotas)
        self.totalPontos = larguraGrid * alturaGrid
        self.depot = self.totalPontos
        self.R = [n for n in range(self.totalPontos) if isRua(n, self.largura, self.altura)]
        self._ruas = set(self.R)
        self.V = [n for n in range(self.totalPontos) if n not in self._ruas]
        self.nodes = self.R + self.V + [self.depot]

        self.dists = self.calcularDistancias()
        self.tempos = self.calcularTempos()
        # O modo legado preserva a matriz de distâncias original.
        self.temposDrone = {(i, j): self.distancia_drone(i, j) * self.escalaGrid / self.velocidadeDrone
                            for i in self.nodes for j in self.nodes}
        self.temposTrator = {(i, j): self.dists[i, j] * self.escalaGrid / self.velocidadeTrator
                             for i in self.R for j in self.R}
        self.rotas = {}

    @property
    def arcos(self):
        # Só o modelo direto necessita desta lista potencialmente grande.
        return [(i, j, k) for i in self.nodes for j in self.nodes
                for k in self.K if i != j]

    def calcularDistancias(self):
        return {(i, j): self.distancia(i, j) for i in self.nodes for j in self.nodes}

    def distancia(self, i, j):
        if i == j:
            return 0
        if self.depot in (i, j):
            outro = j if i == self.depot else i
            return 0 if outro in self._ruas else 1_000_000
        xi, yi = getCoords(i, self.largura)
        xj, yj = getCoords(j, self.largura)
        dx, dy = abs(xi - xj), abs(yi - yj)
        if i not in self._ruas or j not in self._ruas:
            return hypot(dx, dy)
        vi, vj = isVertical(i, self.largura), isVertical(j, self.largura)
        hi = isHorizontal(i, self.largura, self.altura)
        hj = isHorizontal(j, self.largura, self.altura)
        if (hi and vj) or (vi and hj):
            return dx + dy
        # O padrão reproduz os índices do código original. A opção corrigida
        # usa a última linha/coluna real da grade (altura-1, largura-1).
        borda_x = self.altura - int(self.geometria_corrigida)
        borda_y = self.largura - int(self.geometria_corrigida)
        if vi and vj:
            if dy == 0:
                return dx
            return dy + min(xi + xj, 2 * borda_x - xi - xj)
        if dx == 0:
            return dy
        meio = self.largura // 2
        return dx + min(yi + yj, 2 * borda_y - yi - yj,
                        abs(yi - meio) + abs(yj - meio))

    def distancia_drone(self, i, j):
        if i == j or self.depot in (i, j):
            return self.dists[i, j]
        xi, yi = getCoords(i, self.largura)
        xj, yj = getCoords(j, self.largura)
        return hypot(xi - xj, yi - yj)

    @property
    def custos_voo(self):
        return self.dists if self.modo == 'distancia' else self.temposDrone

    @property
    def limite_voo(self):
        return self.maxDistancia if self.modo == 'distancia' else self.tempoMaximoDeVoo

    @property
    def unidade(self):
        return 'unidades de grade' if self.modo == 'distancia' else 'min'

    def custo_trator(self, i, j):
        if self.modo == 'distancia':
            return self.alpha * self.dists[i, j]
        return self.temposTrator[i, j]

    def custo_operacao(self, nos, sincronizar=True):
        voo = sum(self.custos_voo[i, j] for i, j in zip(nos, nos[1:]))
        if self.modo == 'tempo' and sincronizar:
            return max(voo, self.custo_trator(nos[0], nos[-1]))
        return voo

    def calcularTempos(self):
        return {(i, j): self.tempo(i, j) for i in self.nodes for j in self.nodes}

    def tempo(self, i, j):
        if i == j:
            return 0.0
        if self.depot in (i, j):
            outro = j if i == self.depot else i
            return 0.0 if outro in self._ruas else 1_000_000.0

        dist_metros = self.distancia(i, j) * self.escalaGrid

        # Se pelo menos um ponto não for rua, o deslocamento é feito pelo drone
        if i not in self._ruas or j not in self._ruas:
            return dist_metros / self.velocidadeDrone

        # Caso contrário, ambos são ruas e o deslocamento é feito pelo trator
        return dist_metros / self.velocidadeTrator


# Compatibilidade com o nome original.
dadosDoProblema = DadosProblema