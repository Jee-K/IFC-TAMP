"""In a disposable checkout run control.py clear or control.py direct. See README."""
from pathlib import Path
import sys
from split import limit
from access import generate
def main(mode):
    assert mode in ('direct','clear')
    generate('GridE_access')
    limit('matched')
    if mode=='direct':
        p=Path('examples/pybullet/tamp/planner.py')
        s=p.read_text()
        old='        for gi, group in enumerate(problem.group_order):'
        assert s.count(old)==1 and s.count('if gi == 6: break')==1
        s=s.replace(old,"        problem.group_order.remove('grp_3')\n        problem.group_order.insert(0, 'grp_3')\n"+old)
        p.write_text(s.replace('if gi == 6: break','if gi == 0: break'))
if __name__=='__main__':main(sys.argv[1])
