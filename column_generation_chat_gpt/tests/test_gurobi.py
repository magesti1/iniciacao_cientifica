"""Testes de integração: executar em ambiente com licença Gurobi."""
import unittest
from dataclasses import replace
from shutil import which
from dados_problema import DadosProblema

try:
    import gurobipy as gp
except ImportError:
    gp = None


@unittest.skipIf(gp is None, 'gurobipy não instalado')
class TestGurobi(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            with gp.Model() as m:
                m.Params.OutputFlag = 0
                m.addVar()
                m.optimize()
        except gp.GurobiError as erro:
            raise unittest.SkipTest(f'Gurobi indisponível: {erro}')

    def test_direto(self):
        from gurobi_model import runModel, extrair_rotas_direto
        d = DadosProblema(4, 3, 1, 4, alpha=0)
        model, x = runModel(d, arquivo_start=None, limite_tempo=30, log=False)
        with model:
            self.assertEqual(model.Status, gp.GRB.OPTIMAL)
            rotas = extrair_rotas_direto(d, model, x)
            self.assertEqual(set(d.V), set(rotas[0].nos) & set(d.V))
            self.assertAlmostEqual(model.ObjVal, 2)

    def test_cg_variantes(self):
        from geracao_colunas import COM_BALANCO, SEM_BALANCO, gerar_colunas, resolver_mestre_binario
        for config in [COM_BALANCO, SEM_BALANCO, replace(SEM_BALANCO, sincronizar_voo=False)]:
            with self.subTest(config=config):
                d = DadosProblema(4, 3, 1, 4, alpha=0, modo='distancia')
                resultado = gerar_colunas(d, replace(config, tempo_mestre=30, tempo_pricing=30,
                                                     solver_pricing='gurobi'))
                self.assertTrue(resultado.relaxacao_original_certificada)
                self.assertAlmostEqual(resultado.objetivo, 2, places=5)
                self.assertEqual(len(resultado.rotas), len({r.nos for r in resultado.rotas}))
                inteiro = resolver_mestre_binario(d, resultado)
                self.assertIsNotNone(inteiro.objetivo)
                self.assertEqual(set(d.V), {i for r in inteiro.selecionadas for i in r.nos} & set(d.V))
                self.assertIsNotNone(inteiro.ordem)

    @unittest.skipUnless(which('g++'), 'g++ não instalado')
    def test_cg_com_pricing_labeling(self):
        from geracao_colunas import COM_BALANCO, gerar_colunas, resolver_mestre_binario

        dados = DadosProblema(5, 4, 2, 10, modo='distancia')
        config = replace(COM_BALANCO, max_iteracoes=20, tempo_mestre=15, tempo_pricing=15)
        resultado = gerar_colunas(dados, config)
        self.assertGreater(resultado.iteracoes, 1)
        self.assertAlmostEqual(resultado.artificiais, 0)
        self.assertFalse(resultado.relaxacao_original_certificada)
        self.assertTrue(all(len(r.nos) == len(set(r.nos)) for r in resultado.rotas))
        inteiro = resolver_mestre_binario(dados, resultado)
        self.assertEqual(inteiro.status, gp.GRB.OPTIMAL)
        self.assertEqual(set(dados.V),
                         {i for r in inteiro.selecionadas for i in r.nos} & set(dados.V))

    def test_fluxo_caminhao_no_mestre_relaxado_com_balanco(self):
        from mestre import adicionar_coluna, criar_mestre
        from rotas import Rota

        dados = DadosProblema(5, 3, 2, 10, modo='distancia', alpha=2)
        rotas = [Rota((0, 6, 4), 3), Rota((0, 8, 4), 4)]
        lp, cobertura, balanco, artificiais = criar_mestre(
            dados, balancear=True, penalidade_cobertura=100, limite_tempo=30)
        with lp:
            lp.optimize()
            self.assertEqual(lp.Status, gp.GRB.OPTIMAL)
            self.assertAlmostEqual(sum(var.X for var in artificiais), 2)
            y = [adicionar_coluna(lp, r, k, cobertura, balanco) for k, r in enumerate(rotas)]
            lp.optimize()
            self.assertEqual(lp.Status, gp.GRB.OPTIMAL)
            self.assertAlmostEqual(lp.ObjVal, 15)
            self.assertEqual(lp.getVarByName('X[0,4]').VType, gp.GRB.CONTINUOUS)
            pi = {i: restr.Pi for i, restr in cobertura.items()}
            sigma = {i: restr.Pi for i, restr in balanco.items()}
            for r, var in zip(rotas, y):
                self.assertAlmostEqual(var.RC, r.custo_reduzido(pi, sigma))

    def test_mestre_binario_conecta_todos_os_voos_nos_dois_metodos(self):
        from geracao_colunas import COM_BALANCO, SEM_BALANCO, ResultadoCG, resolver_mestre_binario
        from rotas import Rota

        dados = DadosProblema(7, 3, 3, 20, modo='distancia', alpha=2)
        # Sem cortes, os voos em 6 poderiam formar um ciclo separado, de custo zero.
        rotas = [Rota((0, 8, 9, 0), 1), Rota((6, 11, 6), 1), Rota((6, 12, 6), 1)]
        for config in (COM_BALANCO, SEM_BALANCO):
            with self.subTest(balancear=config.balancear):
                cg = ResultadoCG(dados, replace(config, tempo_mestre=30), rotas, [],
                                 None, None, 0, '', False, 0)
                inteiro = resolver_mestre_binario(dados, cg)
                self.assertEqual(inteiro.status, gp.GRB.OPTIMAL)
                self.assertEqual(sorted(inteiro.ordem), [0, 1, 2])
                self.assertAlmostEqual(inteiro.custo_transicoes, 12)
                self.assertAlmostEqual(inteiro.objetivo, 15)

    def test_pricing_sem_coluna(self):
        from pricing import resolver_subproblema
        from generateRoutes import recalcuteDists
        d = DadosProblema(4, 3, 1, 4, alpha=0)
        resultado = resolver_subproblema(d, recalcuteDists(d), {i: 0 for i in d.V}, limite_tempo=30)
        self.assertTrue(resultado.sem_colunas_negativas)
        self.assertFalse(resultado.rotas)

    def test_enumerar(self):
        from generateRoutes import geraRotas
        d = DadosProblema(4, 3, 1, 4)
        rotas = geraRotas(d, max_solucoes=10, limite_tempo=30)
        self.assertEqual(len(rotas), 1)
        self.assertEqual(rotas[0].nos, tuple(d.V))
        self.assertAlmostEqual(rotas[0].custo, 2)


if __name__ == '__main__':
    unittest.main()
