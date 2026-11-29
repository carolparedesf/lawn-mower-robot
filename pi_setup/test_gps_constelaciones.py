"""gps_constelaciones.sh contra un ubxtool falso (no hace falta el receptor ni gpsd).

Correr desde la carpeta del repo:  python3 -m pytest -q pi_setup/test_gps_constelaciones.py
"""
import os
import stat
import subprocess
import tempfile
import textwrap
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, 'gps_constelaciones.sh')

MON_VER = textwrap.dedent("""\
    UBX-MON-VER:
      swVersion EXT CORE 3.01 (107888)
      hwVersion 00080000
      extension ROM BASE 2.01 (75331)
      extension FWVER=SPG 3.01
      extension PROTVER=18.00
      extension GPS;GLO;GAL;BDS
""")


def cfg_gnss(enabled):
    """CFG-GNSS como lo decodifica ubxtool, con las constelaciones de `enabled` habilitadas."""
    blocks = [(0, 'GPS', 'L1C/A'), (1, 'SBAS', 'L1C/A'), (2, 'Galileo', 'E1'), (3, 'BeiDou', 'B1I'),
              (5, 'QZSS', 'L1C/A'), (6, 'GLONASS', 'L1')]
    lines = ['UBX-CFG-GNSS:', ' msgVer 0  numTrkChHw 32 numTrkChUse 32 numConfigBlocks 6']
    for gid, name, sig in blocks:
        on = name.upper() in enabled
        lines.append(f'  gnssId {gid} TrkCh 4 maxTrCh 8 reserved1 0 flags x0101000{1 if on else 0}')
        lines.append(f'   {name} {sig}{" enabled" if on else ""}')
    return '\n'.join(lines) + '\n'


FAKE = textwrap.dedent("""\
    #!/usr/bin/env python3
    import os, sys
    d = os.environ['FAKE_DIR']
    with open(os.path.join(d, 'calls.txt'), 'a') as f:
        f.write(' '.join(sys.argv[1:]) + '\\n')
    args = sys.argv[1:]
    if 'MON-VER' in args:
        sys.stdout.write(open(os.path.join(d, 'mon_ver.txt')).read())
    elif 'CFG-GNSS' in args:
        sys.stdout.write(open(os.path.join(d, 'cfg_gnss.txt')).read())
""")


class Script(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.home = os.path.join(self.tmp, 'home')
        os.makedirs(self.home)
        fake = os.path.join(self.tmp, 'ubxtool')
        with open(fake, 'w') as f:
            f.write(FAKE)
        os.chmod(fake, os.stat(fake).st_mode | stat.S_IEXEC)
        with open(os.path.join(self.tmp, 'mon_ver.txt'), 'w') as f:
            f.write(MON_VER)
        self.set_cfg({'GPS', 'SBAS', 'QZSS', 'GLONASS'})        # de fabrica en un M8: sin Galileo

    def set_cfg(self, enabled):
        with open(os.path.join(self.tmp, 'cfg_gnss.txt'), 'w') as f:
            f.write(cfg_gnss(enabled))

    def run_script(self, *args):
        env = dict(os.environ, HOME=self.home, FAKE_DIR=self.tmp, UBXTOOL=os.path.join(self.tmp, 'ubxtool'))
        return subprocess.run(['bash', SCRIPT, *args], env=env, capture_output=True, text=True, timeout=20)

    def calls(self):
        path = os.path.join(self.tmp, 'calls.txt')
        return open(path).read().splitlines() if os.path.exists(path) else []

    def writes(self):
        return [c for c in self.calls() if ' -e ' in f' {c} ' or ' -d ' in f' {c} ' or 'SAVE' in c]

    def test_estado_solo_lee(self):
        r = self.run_script()
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn('GALILEO  apagada', r.stdout)
        self.assertIn('GLONASS  activa', r.stdout)
        self.assertIn('protocolo 18', r.stdout)
        self.assertEqual(self.writes(), [])
        self.assertIn('-P 18 -p CFG-GNSS', self.calls())

    def test_activar_solo_lo_que_falta_y_guarda(self):
        r = self.run_script('activar', '--si')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(self.writes(), ['-P 18 -e GALILEO', '-P 18 -p SAVE'])
        state = open(os.path.join(self.home, '.gps_constelaciones', 'activadas.txt')).read().split()
        self.assertEqual(state, ['GALILEO'])
        backups = [n for n in os.listdir(os.path.join(self.home, '.gps_constelaciones')) if n.startswith('cfg_gnss_antes_')]
        self.assertEqual(len(backups), 1)

    def test_activar_las_dos(self):
        self.set_cfg({'GPS', 'SBAS', 'QZSS'})
        r = self.run_script('activar', '--si')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(self.writes(), ['-P 18 -e GALILEO', '-P 18 -e GLONASS', '-P 18 -p SAVE'])

    def test_ya_activas_no_cambia_nada(self):
        self.set_cfg({'GPS', 'SBAS', 'QZSS', 'GLONASS', 'GALILEO'})
        r = self.run_script('activar', '--si')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn('ya estan activas', r.stdout)
        self.assertEqual(self.writes(), [])

    def test_simular_no_envia_nada(self):
        r = self.run_script('activar', '--si', '--simular')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn('(simulado)', r.stdout)
        self.assertIn('-e GALILEO', r.stdout)
        self.assertEqual(self.writes(), [])
        self.assertFalse(os.path.exists(os.path.join(self.home, '.gps_constelaciones')))

    def test_sin_confirmar_no_cambia(self):
        env = dict(os.environ, HOME=self.home, FAKE_DIR=self.tmp, UBXTOOL=os.path.join(self.tmp, 'ubxtool'))
        r = subprocess.run(['bash', SCRIPT, 'activar'], env=env, input='n\n', capture_output=True, text=True, timeout=20)
        self.assertIn('Cancelado', r.stdout)
        self.assertEqual(self.writes(), [])

    def test_con_beidou_activa_no_activa_y_explica(self):
        self.set_cfg({'GPS', 'SBAS', 'BEIDOU'})
        r = self.run_script('activar', '--si')
        self.assertNotEqual(r.returncode, 0)
        self.assertIn('BeiDou', r.stderr)
        self.assertEqual(self.writes(), [])

    def test_revertir_apaga_solo_lo_que_activo(self):
        self.run_script('activar', '--si')
        open(os.path.join(self.tmp, 'calls.txt'), 'w').close()
        self.set_cfg({'GPS', 'SBAS', 'QZSS', 'GLONASS', 'GALILEO'})
        r = self.run_script('revertir', '--si')
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(self.writes(), ['-P 18 -d GALILEO', '-P 18 -p SAVE'])   # GLONASS ya estaba: no se toca
        r = self.run_script('revertir', '--si')
        self.assertIn('No hay nada para revertir', r.stdout)

    def test_opcion_desconocida(self):
        r = self.run_script('borrar')
        self.assertNotEqual(r.returncode, 0)
        self.assertEqual(self.writes(), [])


if __name__ == '__main__':
    unittest.main()
