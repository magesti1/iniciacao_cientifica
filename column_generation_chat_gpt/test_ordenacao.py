import unittest
from dados_problema import DadosProblema
from rotas import Rota
from ordenacao import custos_conexoes, ciclos_desconectados, extrair_ordem

class TestOrdenacao(unittest.TestCase):
    def setUp(self):
        self.rotas = [Rota((0,6,4), 10), Rota((0,8,2), 12)]
    def test_custos(self):
        for modo, esperado in [('tempo', 4000/150), ('distancia', 8)]:
            d = DadosProblema(5,5,2,20,modo=modo)
            c = custos_conexoes(d,self.rotas)
            self.assertAlmostEqual(c[0,1],esperado)
            self.assertEqual(c[-1,0],0)
            self.assertEqual(c[1,-1],0)
            self.assertNotIn((0,0),c)
    def test_ciclos(self):
        self.assertEqual([set(s) for s in ciclos_desconectados([(-1,0),(0,-1),(1,2),(2,1)])],[{1,2}])
    def test_ordem(self):
        self.assertEqual(extrair_ordem([(-1,1),(1,0),(0,-1)],[0,1]),[1,0])
    def test_desconexo(self):
        with self.assertRaises(ValueError):
            extrair_ordem([(-1,0),(0,-1),(1,2),(2,1)],[0,1,2])
    def test_um_voo(self):
        self.assertEqual(extrair_ordem([(-1,0),(0,-1)],[0]),[0])

if __name__ == '__main__': unittest.main()
