"""Usa a saída do labeling C++ como fonte de colunas candidatas."""
from contextlib import contextmanager
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from gurobipy import GRB

from pricing import EPS, ResultadoPricing
from resultados import exportar_pricing_csv
from rotas import Rota


@contextmanager
def preparar_labeling():
    fonte = Path(__file__).with_name('labeling_algorithm.cpp')
    with TemporaryDirectory(prefix='cg-labeling-') as pasta:
        executavel = Path(pasta) / 'labeling'
        try:
            subprocess.run(['g++', '-std=c++11', '-O2', str(fonte), '-o', str(executavel)],
                           check=True, capture_output=True, text=True)
        except FileNotFoundError as erro:
            raise RuntimeError('O pricing com labeling requer g++ no PATH.') from erro
        except subprocess.CalledProcessError as erro:
            raise RuntimeError(f'Falha ao compilar o labeling:\n{erro.stderr.strip()}') from erro
        yield executavel


def _rotas_negativas(saida, dados, config, pi, sigma):
    ruas = set(dados.R)
    O = dados.depot
    rotas = {}
    for linha in saida.splitlines():
        _, separador, sequencia = linha.partition(' | rota: ')
        if not separador:
            continue
        caminho = tuple(map(int, sequencia.split()))
        nos = caminho[1:-1]
        if (not nos or caminho[0] != O or caminho[-1] != O + 1
                or nos[0] not in ruas or nos[-1] not in ruas
                or any(i < 0 or i >= O for i in nos)):
            raise ValueError(f'Percurso fora do formato esperado na saída do labeling: {linha}')
        # O SPPRC aceita revisitas, enquanto uma coluna do pricing original é elementar.
        if len(set(nos)) != len(nos) or (dados.modo == 'distancia' and len(nos) == 1):
            continue
        custo = dados.custo_operacao(nos, config.sincronizar_voo)
        if custo > dados.limite_voo + EPS:
            continue
        if (dados.modo == 'distancia' and config.sincronizar_voo
                and custo + EPS < dados.custo_trator(nos[0], nos[-1])):
            continue
        rota = Rota(nos, custo)
        reduzido = rota.custo_reduzido(pi, sigma)
        if reduzido < -EPS:
            rotas[nos] = (reduzido, rota)
    return sorted(rotas.values(), key=lambda item: item[0])


def resolver_subproblema_labeling(executavel, dados, config, pi, sigma):
    csv = executavel.with_name('pricing.csv')
    exportar_pricing_csv(dados, config, pi, sigma, csv)
    status = GRB.SUBOPTIMAL
    try:
        processo = subprocess.run([str(executavel), str(csv)], timeout=config.tempo_pricing,
                                  check=True, capture_output=True, text=True, encoding='utf-8')
        saida = processo.stdout
    except subprocess.TimeoutExpired as erro:
        status = GRB.TIME_LIMIT
        saida = (erro.stdout or b'').decode('utf-8', errors='replace').rpartition('\n')[0]
    except subprocess.CalledProcessError as erro:
        raise RuntimeError(f'Labeling encerrou com código {erro.returncode}: {erro.stderr.strip()}') from erro
    if config.log_solver and saida:
        print(saida, end='')
    candidatos = _rotas_negativas(saida, dados, config, pi, sigma)
    melhor_custo = candidatos[0][0] if candidatos else None
    return ResultadoPricing([rota for _, rota in candidatos], status, melhor_custo, None)
