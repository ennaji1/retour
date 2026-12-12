import sys,unittest,json,hashlib
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from geometrie import starts,project,world_states,GOAL,wrap
from politique import visual_state
from projection import CFG,SIZE
class Geometry(unittest.TestCase):
 def test_roundtrip_with_full_camera_mount(self):
  s=starts(np.random.default_rng(193),1000);c,z=project(s);back=visual_state(c)
  self.assertLess(np.max(abs(s[:,:2]-back[:,:2])),1e-8)
  self.assertLess(np.max(abs(wrap(s[:,2]-back[:,2]))),1e-8)
 def test_capture_untouched_and_reproduced(self):
  chosen=json.loads((ROOT/'config/cible_selectionnee.json').read_text());p=ROOT/chosen['capture']
  self.assertEqual(hashlib.sha256(p.read_bytes()).hexdigest(),chosen['sha256'])
  c,_=project(GOAL);err=np.linalg.norm((c[0]-CFG['cible_coins_normalises'])*SIZE,axis=1)
  self.assertLess(err.max(),1.)
 def test_random_draws_not_mirror_pairs(self):
  s=starts(np.random.default_rng(121230),30)
  self.assertGreater((s[:,1]>0).sum(),0);self.assertGreater((s[:,1]<0).sum(),0)
  self.assertFalse(np.allclose(s[::2,1],-s[1::2,1]))
 def test_physical_dimensions(self):
  self.assertEqual(CFG['entraxe_m'],.515);self.assertEqual(CFG['camera_xyz_essieu_m'],[.17,0,.31])
  self.assertEqual(CFG['roue_folle'],'arriere');self.assertAlmostEqual(CFG['bord_avant_x_m']-CFG['bord_arriere_x_m'],.45)
if __name__=='__main__':unittest.main()
