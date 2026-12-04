import unittest
from dados_problema import DadosProblema
from generateRoutes import recalcuteDists
from main import criar_parser
from rotas import Rota

class TestModos(unittest.TestCase):
    def setUp(self):
        self.d = DadosProblema(5,5,2,20,modo='distancia',alpha=2)
        self.t = DadosProblema(5,5,2,20,modo='tempo')
    def test_limites(self):
        self.assertEqual(self.d.limite_voo,20)
        self.assertEqual(self.t.limite_voo,60)
    def test_matriz_legada(self):
        self.assertIs(self.d.custos_voo,self.d.dists)
        self.assertEqual(self.d.custo_trator(0,4),8)
    def test_velocidades(self):
        self.assertAlmostEqual(self.t.custos_voo[0,4],4000/330)
        self.assertAlmostEqual(self.t.custo_trator(0,4),4000/150)
    def test_operacao(self):
        nos=(0,6,4)
        voo=sum(self.t.custos_voo[i,j] for i,j in zip(nos,nos[1:]))
        self.assertAlmostEqual(self.t.custo_operacao(nos),max(voo,4000/150))
        self.assertAlmostEqual(self.t.custo_operacao(nos,False),voo)
        self.assertEqual(self.d.custo_operacao(nos),sum(self.d.dists[i,j] for i,j in zip(nos,nos[1:])))
    def test_independencia_alpha(self):
        t2=DadosProblema(5,5,2,20,modo='tempo',alpha=9)
        self.assertEqual(t2.custo_operacao((0,6,4)),self.t.custo_operacao((0,6,4)))
    def test_depot_virtual(self):
        self.assertAlmostEqual(recalcuteDists(self.t)[6,self.t.depot],1000/330)
        self.assertEqual(recalcuteDists(self.d)[6,self.d.depot],1)
    def test_cli(self):
        args=criar_parser().parse_args(['--modo','distancia','--alpha','3'])
        self.assertEqual((args.modo,args.alpha),('distancia',3))
        self.assertEqual(criar_parser().parse_args([]).modo,'tempo')
    def test_custo_reduzido(self):
        r=Rota((0,6,4),self.t.custo_operacao((0,6,4)))
        self.assertAlmostEqual(r.custo_reduzido({6:10},{0:2,4:1}),r.custo-11)

if __name__=='__main__': unittest.main()
