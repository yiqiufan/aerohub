"""Evaluate unchanged upstream class and native model at identical fixed inputs.

AST extraction only avoids optional plotting/demo imports. No statement in the
original class is rewritten; it remains an offline baseline, not runtime code.
"""
import ast
import sys
from pathlib import Path
import casadi as ca
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from model import high_lvl_mpc
upstream=Path(sys.argv[1])
tree=ast.parse(upstream.read_text())
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='high_lvl_mpc')
namespace={'ca':ca,'np':np}
exec(compile(ast.Module(body=[cls],type_ignores=[]),str(upstream),'exec'),namespace)
a=namespace['high_lvl_mpc'](1.,.033,3)
b=high_lvl_mpc(1.,.033,3)
functions=[]
for i,model in enumerate((a,b)):
    nlp=model.nlp_dict
    functions.append(ca.Function('check'+str(i),[nlp['x'],nlp['p']],[nlp['f'],nlp['g'],ca.gradient(nlp['f'],nlp['x'])]))
rng=np.random.default_rng(47)
for k in range(10):
    x=rng.normal(size=430);p=rng.normal(size=624)
    p[-1]=.5
    left=functions[0](x,p);right=functions[1](x,p)
    for u,v in zip(left,right):
        np.testing.assert_allclose(np.asarray(u),np.asarray(v),rtol=1e-12,atol=1e-10)
print('PASS 10 fixed-seed inputs: objective, constraints and objective gradient match unchanged upstream class')
