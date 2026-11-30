"""Exercise actual candidate CasADi failure rejection and fresh-solve recovery."""
import ctypes as c
import json
from pathlib import Path


def main():
    root=Path('/opt/avoid-mpc/ws/install/uav_avoid_mpc_native')
    library=c.CDLL(str(root/'lib/libavoid_mpc_solver.so'))
    vector=lambda data:(c.c_double*len(data))(*data)
    library.avoid_mpc_create.restype=c.c_void_p
    library.avoid_mpc_create.argtypes=[c.c_char_p,c.POINTER(c.c_double),c.POINTER(c.c_double),c.POINTER(c.c_double),c.c_double,c.POINTER(c.c_double),c.c_char_p,c.c_int]
    library.avoid_mpc_solve.argtypes=[c.c_void_p,c.POINTER(c.c_double),c.c_int,c.POINTER(c.c_double),c.POINTER(c.c_double),c.POINTER(c.c_double),c.c_char_p,c.c_int]
    library.avoid_mpc_destroy.argtypes=[c.c_void_p]
    weights=vector([50,50,100,100,1,1,1,0,0,0,0,10,50,100,0,1,1,0,1,1,.3,.3,.5,1,1.2])
    error=c.create_string_buffer(2048)
    solver=library.avoid_mpc_create(str(root/'share/uav_avoid_mpc_native/model/avoid_mpc_model.so').encode(),weights,vector([1,1,1,1]),vector([6.09837416,6.21675029,15.79816293,0]),.85,vector([5,15,10,10]),error,len(error))
    if not solver:raise RuntimeError(error.value.decode())
    p=[0.]*590;p[2]=2
    for k in range(30):p[10+10*k+2]=2
    p[310:580]=[10000.]*270;p[582]=2
    u=vector([0]*4);states=vector([0]*300);residual=c.c_double()
    def solve(parameters):
        accepted=library.avoid_mpc_solve(solver,vector(parameters),590,u,states,c.byref(residual),error,len(error))
        return {'accepted':bool(accepted),'status':error.value.decode(),'residual':residual.value}
    try:
        initial=solve(p)
        bad=list(p);bad[7]=1.e100;failure=solve(bad)
        fresh=solve(p)
        report={'initial':initial,'real_failed_solve':failure,'fresh_recovery':fresh}
        if not initial['accepted'] or failure['accepted'] or not fresh['accepted']:raise RuntimeError(json.dumps(report))
        print(json.dumps(report,indent=2))
    finally:library.avoid_mpc_destroy(solver)


if __name__=='__main__':main()
