#pragma once
/* C boundary isolates CasADi wheel's libstdc++ ABI from Humble's C++ ABI. */
#ifdef __cplusplus
extern "C" {
#endif
void *avoid_mpc_create(const char *model, const double *weights,
                      const double *gain, const double *tau, double radius,
                      const double *limits, char *error, int error_size);
/* parameters = current[10], references[30*10], obstacles[30*3*3], target[10]. */
int avoid_mpc_solve(void *solver, const double *parameters, int parameter_count,
                    double *controls, double *states, double *residual,
                    char *status, int status_size);
/* Optional diagnostic stream: native-endian AVMPC01 records, no solver policy changes. */
int avoid_mpc_trace(void *solver, const char *path);
void avoid_mpc_destroy(void *solver);
#ifdef __cplusplus
}
#endif
