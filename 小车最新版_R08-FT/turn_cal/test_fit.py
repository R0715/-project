import unittest
from fit import candidate

class FitTest(unittest.TestCase):
    def setUp(self):
        self.rows=[]
        for mode,l,r,angle in [('PIVOT_L',-1450,1450,180),('PIVOT_R',1450,-1450,180),
                               ('ARC_L',4000,6000,128),('ARC_R',6000,4000,121)]:
            self.rows.extend([dict(degrees=str(angle),log=f'[STM32] CAL2 {mode} LOCKED WHY=TARGET MASK=0 CLEAR=1 ENC={l},{r}') for _ in range(2)])
    def test_valid(self):
        result=candidate(self.rows)
        self.assertAlmostEqual(result['track_drive_mm'],133.6,delta=1)
        self.assertAlmostEqual(result['track_pivot_mm'],134.0,delta=1)
    def test_invalid(self):
        for s in ('ASYMMETRY','RANGE','STALL'):
            bad=dict(self.rows[0],log=self.rows[0]['log'].replace('TARGET',s))
            with self.assertRaises(ValueError): candidate(self.rows+[bad])
        for rows in (self.rows[:4],self.rows[1:],self.rows+[dict(self.rows[0],degrees='75')]):
            with self.assertRaises(ValueError): candidate(rows)

if __name__=='__main__': unittest.main()
