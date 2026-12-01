import unittest
import tempfile
from pathlib import Path
from dados_problema import DadosProblema
from generateRoutes import recalcuteDists
from rotas import Rota, extrair_rota, subtour, ordenar_rotas_balanceadas
from resultados import desenhar_rotas, pasta_experimento


class TestDados(unittest.TestCase):
    def test_grade_e_distancias(self):
        d = DadosProblema(5, 4, 2, 8)
        self.assertEqual(d.V, [6, 8, 11, 13])
        self.assertEqual(d.maxVoos, 8)
        self.assertEqual(d.dists[d.depot, 6], 1_000_000)
        self.assertEqual(d.dists[d.depot, 0], 0)
        self.assertEqual(d.dists[6, 13], 5 ** .5)
        self.assertTrue(all(d.dists[i, j] == d.dists[j, i] for i in d.nodes for j in d.nodes))
        self.assertEqual(len(d.arcos), 2 * 21 * 20)

    def test_geometria_legada_e_corrigida(self):
        antigo = DadosProblema(7, 7, 1, 8)
        novo = DadosProblema(7, 7, 1, 8, geometria_corrigida=True)
        self.assertEqual(antigo.dists[35, 41], 10)
        self.assertEqual(novo.dists[35, 41], 8)

    def test_depot_virtual(self):
        d = DadosProblema(9, 9, 2, 8)
        custos = recalcuteDists(d)
        self.assertEqual(custos[20, d.depot], 2)
        self.assertEqual(d.dists[20, d.depot], 1_000_000)
        self.assertEqual(custos[0, d.depot], 0)

    def test_limites_independentes(self):
        d = DadosProblema(5, 5, 2, 12, maxVoos=4)
        self.assertEqual(d.maxVoos, 4)
        self.assertEqual(d.maxDistancia, 12)


class TestRotas(unittest.TestCase):
    def test_extrair_revisita(self):
        arcos = [(0, 1), (1, 2), (2, 1), (1, 3), (3, 0)]
        rota = extrair_rota(arcos, 0, {a: 1 for a in arcos})
        self.assertEqual(rota.nos, (1, 2, 1, 3))
        self.assertEqual(rota.custo, 5)

    def test_rejeitar_subciclo(self):
        arcos = [(0, 1), (1, 0), (2, 3), (3, 2)]
        with self.assertRaises(ValueError):
            extrair_rota(arcos, 0, {a: 1 for a in arcos})
        ciclos = subtour(dict(arcos), range(4))
        self.assertEqual({frozenset(c) for c in ciclos}, {frozenset([0, 1]), frozenset([2, 3])})

    def test_custo_reduzido(self):
        r = Rota((1, 5, 2), 10)
        self.assertEqual(r.custo_reduzido({5: 8}, {1: 4, 2: 1}), -1)
        self.assertEqual([r.balanco(i) for i in (1, 2, 5)], [1, -1, 0])
        self.assertEqual(r.cobertura(5), 1)

    def test_circuitos(self):
        rotas = [Rota((1, 7, 2), 3), Rota((2, 8, 1), 3), Rota((3, 9, 3), 3)]
        circuitos = ordenar_rotas_balanceadas(rotas)
        self.assertEqual(len(circuitos), 2)
        for circuito in circuitos:
            for a, b in zip(circuito, circuito[1:] + circuito[:1]):
                self.assertEqual(a.fim, b.inicio)
        self.assertIsNone(ordenar_rotas_balanceadas(rotas[:1]))

    def test_exportacao_png_e_pastas(self):
        d = DadosProblema(5, 5, 2, 8)
        with tempfile.TemporaryDirectory() as base:
            pasta = pasta_experimento(base, d, 'teste')
            outra = pasta_experimento(base, d, 'teste')
            self.assertNotEqual(pasta, outra)
            imagem = pasta / 'rotas.png'
            desenhar_rotas(d, [Rota((1, 6, 11, 10), 3)], imagem, 'Teste')
            self.assertTrue(imagem.read_bytes().startswith(b'\x89PNG'))


if __name__ == '__main__':
    unittest.main()
