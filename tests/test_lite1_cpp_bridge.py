import json
from pathlib import Path
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[1]


class NativeCommandTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.binary = ROOT / 'build/lite1_hand_bridge'
        assert cls.binary.is_file(), 'C++ bridge not built'

    def request(self, action, **changes):
        cfg = json.loads((ROOT / 'config/lite1_pick_place.json').read_text())
        cfg['grasp_currents_pct'] = {k: 5 for k in cfg['open_angles_deg'] if k != 'THUMB_TMC_AA'}
        cfg.update(changes)
        p = subprocess.run([str(self.binary), '--describe'],
            input=json.dumps({'action': action, **cfg})+'\n', text=True, capture_output=True, timeout=5)
        return json.loads(p.stdout.splitlines()[1])

    def test_grasp_keeps_thumb_aa_in_position_and_flexors_in_current(self):
        reply = self.request('grasp')
        self.assertTrue(reply['ok'], reply)
        self.assertEqual(reply['mode'], 'CUSTOM')
        self.assertEqual(len(reply['commands']), 6)
        for cmd in reply['commands']:
            self.assertEqual(cmd['state'], 1)
            self.assertEqual(cmd['loop'], 1)
            self.assertEqual(cmd['mode'], 0 if cmd['joint'] == 'THUMB_TMC_AA' else 2)
            if cmd['joint'] != 'THUMB_TMC_AA':
                self.assertEqual(cmd['current'], 5)

    def test_release_restores_pregrasp_without_rotating_thumb_away(self):
        reply = self.request('open')
        self.assertEqual(reply['mode'], 'POSITION')
        cfg = json.loads((ROOT / 'config/lite1_pick_place.json').read_text())
        for cmd in reply['commands']:
            self.assertEqual(cmd['mode'], 0)
            self.assertEqual(cmd['angle'], cfg['open_angles_deg'][cmd['joint']])
            self.assertGreater(cmd['velocity'], 0)
            self.assertGreater(cmd['current'], 0)

    def test_unconfigured_grasp_is_rejected(self):
        cfg = json.loads((ROOT / 'config/lite1_pick_place.json').read_text())
        currents = {k: 0 for k in cfg['open_angles_deg'] if k != 'THUMB_TMC_AA'}
        self.assertFalse(self.request('grasp', grasp_currents_pct=currents)['ok'])

    def test_out_of_range_or_fractional_current_is_rejected(self):
        for value in (101, -101, 0.5):
            currents = {k: value for k in ('THUMB_TMC_FE','FF_MCP','MF_MCP','RF_MCP','LF_MCP')}
            self.assertFalse(self.request('grasp', grasp_currents_pct=currents)['ok'])


if __name__ == '__main__':
    unittest.main()
