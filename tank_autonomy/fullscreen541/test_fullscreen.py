import unittest,struct,socket
from space_input import eligible,owner
class FullScreen(unittest.TestCase):
    def test_loopback(self):
        ip=socket.inet_aton('127.0.0.1')
        def row(port,dest,pid):
            return struct.pack('<I4sI4sII',5,ip,socket.htons(port),ip,socket.htons(dest),pid)
        table=struct.pack('<I',3)+row(5000,51111,43)+row(51111,5000,75)+row(51112,5000,82)
        self.assertEqual(owner(table,51111),75)
        self.assertIsNone(owner(table,51113))
    def test_focus(self):
        self.assertTrue(eligible(12,(12,30),None,34,33.5))
        self.assertFalse(eligible(13,(12,30),None,34,33.5))
        self.assertFalse(eligible(12,(12,30),None,34,30))
        self.assertFalse(eligible(12,(12,20),None,34,33.5))
        self.assertFalse(eligible(12,None,None,34,33.5))
        self.assertTrue(eligible(12,None,12,34,33.5))
