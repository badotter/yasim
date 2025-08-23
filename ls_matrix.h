// ls_matrix.h - FlightGear Matrix Library Header (ported for WASM)
// Original from LaRCsim (Langley Research Center Simulator)
// Based on Numerical Recipes in C

#ifndef LS_MATRIX_H
#define LS_MATRIX_H

#include <stdlib.h>
#include <stdio.h>
#include <math.h>

#define NR_END 1

#ifdef __cplusplus
extern "C" {
#endif

/* Matrix creation & destruction routines */
int *nr_ivector(long nl, long nh);
double **nr_matrix(long nrl, long nrh, long ncl, long nch);

void nr_free_ivector(int *v, long nl);
void nr_free_matrix(double **m, long nrl, long nrh, long ncl, long nch);

/* Gauss-Jordan inversion routine */
int nr_gaussj(double **a, int n, double **b, int m);

/* Matrix utility routines */
void nr_copymat(double **orig, int n, double **copy);
void nr_multmat(double **m1, int n, double **m2, double **prod);
void nr_printmat(double **a, int n);

/* Test routine */
void testmat(void);

#ifdef __cplusplus
}
#endif

#endif // LS_MATRIX_H