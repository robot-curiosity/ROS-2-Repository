import struct
from pathlib import Path
root=Path('vendor/SO-ARM100/Simulation/SO101/assets')
for name in ['moving_jaw_so101_v1','wrist_roll_follower_so101_v1']:
    b=(root/(name+'.stl')).read_bytes()
    n=struct.unpack_from('<I',b,80)[0]
    vs=[struct.unpack_from('<3f',b,84+i*50+12+j*12) for i in range(n) for j in range(3)]
    print(name,n,[(min(v[k] for v in vs),max(v[k] for v in vs)) for k in range(3)])
    tip=[v for v in vs if (v[2]>.06 if name.startswith('wrist') else v[1]<-.05)]
    print('tip',[(min(v[k] for v in tip),max(v[k] for v in tip)) for k in range(3)])
