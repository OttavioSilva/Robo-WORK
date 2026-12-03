"""ALVO_IDS (25/11): a coleta mira so nos cubos pedidos pelo executor e responde 'ok <id>'."""
import unittest

from garra_coleta.alcance_cubo import id_aceito, ids_do_pedido, resposta_ok
from garra_coleta.camera_cubo import escolher_cubo


def cubo(i, x):
    return {'id': i, 'xyz': (x, 0.0, 0.0)}


class TestPedido(unittest.TestCase):
    def test_ids_do_executor(self):
        self.assertEqual(ids_do_pedido('{"area": "WS_1", "objetos": ["3", "7"]}'), [3, 7])

    def test_pedido_sem_objetos_ou_invalido(self):
        self.assertEqual(ids_do_pedido('{"area": "WS_1"}'), [])
        self.assertEqual(ids_do_pedido('coleta'), [])
        self.assertEqual(ids_do_pedido('[1, 2]'), [])
        self.assertEqual(ids_do_pedido('{"objetos": ["x", 4]}'), [4])

    def test_resposta(self):
        self.assertEqual(resposta_ok(7), 'ok 7')
        self.assertEqual(resposta_ok(None), 'ok')

    def test_id_aceito(self):
        self.assertTrue(id_aceito(None, []))     # sem lista: como antes
        self.assertTrue(id_aceito(5, []))
        self.assertTrue(id_aceito(3, [3, 7]))
        self.assertFalse(id_aceito(5, [3, 7]))
        self.assertFalse(id_aceito(None, [3, 7]))  # ID desconhecido nao vale com pedido


class TestEscolha(unittest.TestCase):
    def test_mais_perto_entre_os_pedidos(self):
        cubos = [cubo(1, 0.40), cubo(3, 0.50), cubo(7, 0.45)]
        self.assertEqual(escolher_cubo(cubos, None, [3, 7])['id'], 7)

    def test_nenhum_pedido_visivel(self):
        self.assertIsNone(escolher_cubo([cubo(1, 0.40), cubo(2, 0.42)], None, [3]))

    def test_sem_pedido_como_antes(self):
        cubos = [cubo(1, 0.45), cubo(2, 0.40)]
        self.assertEqual(escolher_cubo(cubos)['id'], 2)
        self.assertEqual(escolher_cubo(cubos, 1)['id'], 1)
        self.assertIsNone(escolher_cubo([]))

    def test_pedido_vale_mais_que_id_fixo(self):
        cubos = [cubo(1, 0.45), cubo(3, 0.40)]
        self.assertEqual(escolher_cubo(cubos, 1, [3])['id'], 3)


if __name__ == '__main__':
    unittest.main()
