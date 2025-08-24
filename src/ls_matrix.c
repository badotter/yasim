// ls_matrix.c - FlightGear Matrix Library (ported for WASM)
// Original from LaRCsim (Langley Research Center Simulator)
// Based on Numerical Recipes in C by Press, et al.

#include "ls_matrix.h"

#define SWAP(a,b) {temp=(a);(a)=(b);(b)=temp;}

int *nr_ivector(long nl, long nh)
{
    int *v;
    v = (int *)malloc((size_t)((nh-nl+1+NR_END)*sizeof(int)));
    if (!v) {
        printf("Memory allocation failure in nr_ivector\n");
        return NULL;
    }
    return v-nl+NR_END;
}

double **nr_matrix(long nrl, long nrh, long ncl, long nch)
/* allocate a double matrix with subscript range m[nrl..nrh][ncl..nch] */
{
    long i, nrow=nrh-nrl+1, ncol=nch-ncl+1;
    double **m;

    /* allocate pointers to rows */
    m = (double **)malloc((size_t)((nrow+NR_END)*sizeof(double*)));
    if (!m) {
        printf("Memory failure in routine 'nr_matrix'.\n");
        return NULL;
    }

    m += NR_END;
    m -= nrl;

    /* allocate rows and set pointers to them */
    m[nrl] = (double *)malloc((size_t)((nrow*ncol+NR_END)*sizeof(double)));
    if (!m[nrl]) {
        printf("Memory failure in routine 'nr_matrix'\n");
        return NULL;
    }

    m[nrl] += NR_END;
    m[nrl] -= ncl;

    for (i=nrl+1; i<=nrh; i++) 
        m[i] = m[i-1] + ncol;

    return m;
}

void nr_free_ivector(int *v, long nl)
{
    if (v) free((char *)(v+nl-NR_END));
}

void nr_free_matrix(double **m, long nrl, long nrh, long ncl, long nch)
/* free a double matrix allocated by nr_matrix() */
{
    if (m) {
        if (m[nrl]) free((char *)(m[nrl]+ncl-NR_END));
        free((char *)(m+nrl-NR_END));
    }
}

int nr_gaussj(double **a, int n, double **b, int m)
/* Linear equation solution by Gauss-Jordan elimination. a[1..n][1..n] is */
/* the input matrix. b[1..n][1..m] is input containing the m right-hand   */
/* side vectors. On output, a is replaced by its matrix inverse, and b is  */
/* replaced by the corresponding set of solution vectors.                 */
/* Note: this routine modified by EBJ to make b optional, if m == 0 */
{
    int *indxc, *indxr, *ipiv;
    int i, icol = 0, irow = 0, j, k, l, ll;
    double big, dum, pivinv, temp;
    int bexists = ((m != 0) && (b != 0));

    indxc = nr_ivector(1, n);        /* The integer arrays ipiv, indxr, and  */
    indxr = nr_ivector(1, n);        /* indxc are used for pivot bookkeeping */
    ipiv = nr_ivector(1, n);
    
    if (!indxc || !indxr || !ipiv) {
        if (indxc) nr_free_ivector(indxc, 1);
        if (indxr) nr_free_ivector(indxr, 1);
        if (ipiv) nr_free_ivector(ipiv, 1);
        return -1;
    }
    
    for (j=1; j<=n; j++) ipiv[j] = 0;

    for (i=1; i<=n; i++) {                /* This is the main loop over columns        */
        big = 0.0;
        for (j=1; j<=n; j++) {        /* This is outer loop of pivot search        */
            if (ipiv[j] != 1) {
                for (k=1; k<=n; k++) {
                    if (ipiv[k] == 0) {
                        if (fabs(a[j][k]) >= big) {
                            big = fabs(a[j][k]);
                            irow = j;
                            icol = k;
                        }
                    } else if (ipiv[k] > 1) {
                        nr_free_ivector(ipiv, 1);
                        nr_free_ivector(indxr, 1);
                        nr_free_ivector(indxc, 1);
                        return -1; /* Singular matrix */
                    }
                }
            }
        }
        ++(ipiv[icol]);

        /* We now have the pivot element, so we interchange rows, if needed,  */
        /* to put the pivot element on the diagonal. */
        if (irow != icol) {
            for (l=1; l<=n; l++) SWAP(a[irow][l], a[icol][l])
            if (bexists) {
                for (l=1; l<=m; l++) SWAP(b[irow][l], b[icol][l])
            }
        }
        indxr[i] = irow;                /* We are now ready to divide the pivot row by the */
        indxc[i] = icol;                /* pivot element, located at irow and icol.        */
        if (a[icol][icol] == 0.0) {
            nr_free_ivector(ipiv, 1);
            nr_free_ivector(indxr, 1);
            nr_free_ivector(indxc, 1);
            return -1; /* Singular matrix */
        }
        pivinv = 1.0/a[icol][icol];
        a[icol][icol] = 1.0;
        for (l=1; l<=n; l++) a[icol][l] *= pivinv;
        if (bexists) {
            for (l=1; l<=m; l++) b[icol][l] *= pivinv;
        }
        for (ll=1; ll<=n; ll++) {        /* Next, we reduce the rows...                */
            if (ll != icol) {                /* ...except for the pivot one, of course.        */
                dum = a[ll][icol];
                a[ll][icol] = 0.0;
                for (l=1; l<=n; l++) a[ll][l] -= a[icol][l]*dum;
                if (bexists) {
                    for (l=1; l<=m; l++) b[ll][l] -= b[icol][l]*dum;
                }
            }
        }
    }
    /* This is the end of the main loop over columns. All that remains is */
    /* to unscramble the solution in view of the column interchanges.     */
    /* We do this by interchanging pairs of columns in the reverse order */
    /* that the permutation was built up.                                 */
                        
    for (l=n; l>=1; l--) {
        if (indxr[l] != indxc[l]) {
            for (k=1; k<=n; k++) {
                SWAP(a[k][indxr[l]], a[k][indxc[l]])
            }
        }
    }

    /* Clean up and return success */
    nr_free_ivector(ipiv, 1);
    nr_free_ivector(indxr, 1);
    nr_free_ivector(indxc, 1);

    return 0;        /* indicate success */
}

void nr_copymat(double **orig, int n, double **copy)
/* overwrites matrix 'copy' with copy of matrix 'orig' */
{
    long i, j;
    
    if ((orig==0) || (copy==0) || (n==0)) return;
    
    for (i=1; i<=n; i++) {
        for (j=1; j<=n; j++) {
            copy[i][j] = orig[i][j];
        }
    }
}

void nr_multmat(double **m1, int n, double **m2, double **prod)
{
    long i, j, k;
    
    if ((m1==0) || (m2==0) || (prod==0) || (n==0)) return;
    
    for (i=1; i<=n; i++) {
        for (j=1; j<=n; j++) {
            prod[i][j] = 0.0;
            for(k=1; k<=n; k++) {
                prod[i][j] += m1[i][k] * m2[k][j];
            }
        }
    }
}

void nr_printmat(double **a, int n)
{
    int i, j;
    
    printf("\n");
    for(i=1; i<=n; i++) {
        for(j=1; j<=n; j++) {
            printf("% 9.4f ", a[i][j]);
        }
        printf("\n");
    }
    printf("\n");
}

void testmat(void)
/* Test function for matrix operations */
{
    double **mat1, **mat2, **mat3;
    int i, j, n = 3;  // Small test matrix

    printf("Testing FlightGear matrix library...\n");
    
    mat1 = nr_matrix(1, n, 1, n);
    mat2 = nr_matrix(1, n, 1, n);
    mat3 = nr_matrix(1, n, 1, n);

    if (!mat1 || !mat2 || !mat3) {
        printf("Matrix allocation failed!\n");
        return;
    }

    /* Create a simple test matrix */
    for(i=1; i<=n; i++) {
        for(j=1; j<=n; j++) {
            mat1[i][j] = (i == j) ? 2.0 : 1.0;  // Simple test matrix
        }
    }

    printf("Original matrix:\n");
    nr_printmat(mat1, n);
    
    nr_copymat(mat1, n, mat2);

    int result = nr_gaussj(mat2, n, 0, 0);

    if (result != 0) {
        printf("Matrix inversion failed - singular matrix\n");
    } else {
        printf("Inverted matrix:\n");
        nr_printmat(mat2, n);
        
        nr_multmat(mat1, n, mat2, mat3);
        
        printf("Original multiplied by inverse (should be identity):\n");
        nr_printmat(mat3, n);
    }

    nr_free_matrix(mat1, 1, n, 1, n);
    nr_free_matrix(mat2, 1, n, 1, n);
    nr_free_matrix(mat3, 1, n, 1, n);
    
    printf("Matrix test complete.\n");
}