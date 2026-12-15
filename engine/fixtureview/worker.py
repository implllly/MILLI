"""Reuse AC-One geometry, camera calibration and film in a dedicated rendering process."""
from pathlib import Path
import sys
sys.path.insert(1,str(Path.cwd()))
sys.path.insert(2,str(Path('usbbay').resolve()))
# The directory of this executable provides the electronics workcell interface.
import electronics
assert Path(electronics.__file__).resolve()==Path('fixtureview/electronics.py').resolve()
if len(sys.argv)==2:
    import usbbay.render
elif len(sys.argv)==3 and sys.argv[2]=='sight':
    from review import visibility_worker
else:raise SystemExit('Specify a station scene directory')
