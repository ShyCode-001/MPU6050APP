"""Compare C++ causal replay with frozen Python 15D_ALL output (requires numpy/pandas)."""
import sys
from pathlib import Path
import numpy as np
import pandas as pd
base=Path(__file__).resolve().parents[1]
a=pd.read_csv(sys.argv[1] if len(sys.argv)>1 else base/'reference/cpp_replay.csv')
b=pd.read_csv(base/'reference/python_15D_ALL.csv')
assert len(a)==len(b), 'frame count differs'
assert np.allclose(a.time_s,b.time_s,atol=1e-12,rtol=0)
assert np.array_equal(a.initialized,b.initialized)
m=a.initialized.astype(bool)
assert np.array_equal(a.stationary[m],b.stationary[m])
for title,cols in [('position',['px','py','pz']),('velocity',['vx','vy','vz']),('bias',['ba_x','ba_y','ba_z','bg_x','bg_y','bg_z']),('sigma',['sigma'])]:
    error=np.max(np.abs(a.loc[m,cols].values-b.loc[m,cols].values)); print(title,error); assert error<1e-8
assert a.iloc[-1][['zupt_count','zaru_count','gravity_count']].tolist()==[451,86,87]
print('PASS')
