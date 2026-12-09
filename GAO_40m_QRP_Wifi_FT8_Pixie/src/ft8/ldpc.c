//
// LDPC decoder for FT8.
//
// given a 174-bit codeword as an array of log-likelihood of zero,
// return a 174-bit corrected codeword, or zero-length array.
// last 87 bits are the (systematic) plain-text.
// this is an implementation of the sum-product algorithm
// from Sarah Johnson's Iterative Error Correction book.
// codeword[i] = log ( P(x=0) / P(x=1) )
//

#include "ldpc.h"
#include "constants.h"

#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <stdint.h>

static int ldpc_check(uint8_t codeword[]);
static float fast_tanh(float x);
static float fast_atanh(float x);

// codeword is 174 log-likelihoods.
// plain is a return value, 174 ints, to be 0 or 1.
// max_iters is how hard to try.
// ok == 87 means success.
void ldpc_decode(float codeword[], int max_iters, uint8_t plain[], int* ok)
{
    float m[FTX_LDPC_M][FTX_LDPC_N]; // ~60 kB
    float e[FTX_LDPC_M][FTX_LDPC_N]; // ~60 kB
    int min_errors = FTX_LDPC_M;

    for (int j = 0; j < FTX_LDPC_M; j++)
    {
        for (int i = 0; i < FTX_LDPC_N; i++)
        {
            m[j][i] = codeword[i];
            e[j][i] = 0.0f;
        }
    }

    for (int iter = 0; iter < max_iters; iter++)
    {
        for (int j = 0; j < FTX_LDPC_M; j++)
        {
            for (int ii1 = 0; ii1 < kFTX_LDPC_Num_rows[j]; ii1++)
            {
                int i1 = kFTX_LDPC_Nm[j][ii1] - 1;
                float a = 1.0f;
                for (int ii2 = 0; ii2 < kFTX_LDPC_Num_rows[j]; ii2++)
                {
                    int i2 = kFTX_LDPC_Nm[j][ii2] - 1;
                    if (i2 != i1)
                    {
                        a *= fast_tanh(-m[j][i2] / 2.0f);
                    }
                }
                e[j][i1] = -2.0f * fast_atanh(a);
            }
        }

        for (int i = 0; i < FTX_LDPC_N; i++)
        {
            float l = codeword[i];
            for (int j = 0; j < 3; j++)
                l += e[kFTX_LDPC_Mn[i][j] - 1][i];
            plain[i] = (l > 0) ? 1 : 0;
        }

        int errors = ldpc_check(plain);

        if (errors < min_errors)
        {
            // Update the current best result
            min_errors = errors;

            if (errors == 0)
            {
                break; // Found a perfect answer
            }
        }

        for (int i = 0; i < FTX_LDPC_N; i++)
        {
            for (int ji1 = 0; ji1 < 3; ji1++)
            {
                int j1 = kFTX_LDPC_Mn[i][ji1] - 1;
                float l = codeword[i];
                for (int ji2 = 0; ji2 < 3; ji2++)
                {
                    if (ji1 != ji2)
                    {
                        int j2 = kFTX_LDPC_Mn[i][ji2] - 1;
                        l += e[j2][i];
                    }
                }
                m[j1][i] = l;
            }
        }
    }

    *ok = min_errors;
}

//
// does a 174-bit codeword pass the FT8's LDPC parity checks?
// returns the number of parity errors.
// 0 means total success.
//
static int ldpc_check(uint8_t codeword[])
{
    int errors = 0;

    for (int m = 0; m < FTX_LDPC_M; ++m)
    {
        uint8_t x = 0;
        for (int i = 0; i < kFTX_LDPC_Num_rows[m]; ++i)
        {
            x ^= codeword[kFTX_LDPC_Nm[m][i] - 1];
        }
        if (x != 0)
        {
            ++errors;
        }
    }
    return errors;
}

// VU3GAO: fixed-point normalized min-sum decoder (the ESP32-C3 has no FPU, and the float
// sum-product version took ~60 ms per candidate there).  The parity-check structure is turned
// once into a flat edge list in RAM (522 edges), so each iteration is one pass over the bits
// and one combined parity-check / update pass over the checks.  Same interface as before.
#define LDPC_NE (FTX_LDPC_N * 3)
#ifndef LDPC_STALL
#define LDPC_STALL 6           // give up after this many iterations without progress
#endif
#ifdef ESP_PLATFORM
#define LDPC_FAST __attribute__((section(".iram1")))
#else
#define LDPC_FAST
#endif
static int16_t ldpc_c2v[LDPC_NE];          // check -> bit messages, one per edge
static uint8_t ldpc_ebit[LDPC_NE];         // edge -> bit (edges grouped by check)
static uint16_t ldpc_cstart[FTX_LDPC_M + 1];
static uint16_t ldpc_bedge[FTX_LDPC_N][3]; // bit -> its three edges
static bool ldpc_ready = false;

static void ldpc_build(void)
{
    uint8_t used[FTX_LDPC_N] = {0};
    int e = 0;
    for (int m = 0; m < FTX_LDPC_M; ++m)
    {
        ldpc_cstart[m] = (uint16_t)e;
        for (int i = 0; i < kFTX_LDPC_Num_rows[m]; ++i)
        {
            const int n = kFTX_LDPC_Nm[m][i] - 1;
            ldpc_ebit[e] = (uint8_t)n;
            ldpc_bedge[n][used[n]++] = (uint16_t)e;
            ++e;
        }
    }
    ldpc_cstart[FTX_LDPC_M] = (uint16_t)e;
    ldpc_ready = true;
}

LDPC_FAST void bp_decode(float codeword[], int max_iters, uint8_t plain[], int* ok)
{
    static int16_t ch[FTX_LDPC_N];         // channel LLR, log(p0/p1) convention, x8
    static int16_t tot[FTX_LDPC_N];        // bit totals
    if (!ldpc_ready)
        ldpc_build();
    for (int n = 0; n < FTX_LDPC_N; ++n)
    {
        float v = -codeword[n] * 8.0f;
        if (v > 2047.0f) v = 2047.0f;
        if (v < -2047.0f) v = -2047.0f;
        ch[n] = (int16_t)v;
    }
    memset(ldpc_c2v, 0, sizeof(ldpc_c2v));
    int min_errors = FTX_LDPC_M, best_iter = 0;

    for (int iter = 0; iter < max_iters; ++iter)
    {
        if (iter - best_iter > LDPC_STALL && min_errors > 4)
            break; // no progress for 6 iterations: give up early (saves most of the time on noise)

        int plain_sum = 0;
        for (int n = 0; n < FTX_LDPC_N; ++n)
        {
            const uint16_t* be = ldpc_bedge[n];
            int32_t s = ch[n] + ldpc_c2v[be[0]] + ldpc_c2v[be[1]] + ldpc_c2v[be[2]];
            if (s > 8191) s = 8191;
            if (s < -8191) s = -8191;
            tot[n] = (int16_t)s;
            plain[n] = (s < 0) ? 1 : 0;
            plain_sum += plain[n];
        }
        if (plain_sum == 0)
            break; // converged to all-zeros, which is prohibited

        int errors = 0;
        for (int m = 0; m < FTX_LDPC_M; ++m)
        {
            const int e0 = ldpc_cstart[m], e1 = ldpc_cstart[m + 1];
            int sgn = 0, min1 = 32767, min2 = 32767, idx = e0, par = 0;
            for (int e = e0; e < e1; ++e)
            {
                const int n = ldpc_ebit[e];
                par ^= plain[n];
                int x = tot[n] - ldpc_c2v[e];
                if (x < 0) { sgn ^= 1; x = -x; }
                if (x < min1) { min2 = min1; min1 = x; idx = e; }
                else if (x < min2) min2 = x;
            }
            errors += par;
            const int a1 = (min1 * 3) >> 2, a2 = (min2 * 3) >> 2;    // normalisation factor 0.75
            for (int e = e0; e < e1; ++e)
            {
                const int neg = sgn ^ ((tot[ldpc_ebit[e]] - ldpc_c2v[e]) < 0);
                const int mag = (e == idx) ? a2 : a1;
                ldpc_c2v[e] = (int16_t)(neg ? -mag : mag);
            }
        }
        if (errors < min_errors)
        {
            min_errors = errors;
            best_iter = iter;
            if (errors == 0)
                break; // plain[] holds the codeword (computed before this update)
        }
    }
    *ok = min_errors;
}

// Ideas for approximating tanh/atanh:
// * https://varietyofsound.wordpress.com/2011/02/14/efficient-tanh-computation-using-lamberts-continued-fraction/
// * http://functions.wolfram.com/ElementaryFunctions/ArcTanh/10/0001/
// * https://mathr.co.uk/blog/2017-09-06_approximating_hyperbolic_tangent.html
// * https://math.stackexchange.com/a/446411

static float fast_tanh(float x)
{
    if (x < -4.97f)
    {
        return -1.0f;
    }
    if (x > 4.97f)
    {
        return 1.0f;
    }
    float x2 = x * x;
    // float a = x * (135135.0f + x2 * (17325.0f + x2 * (378.0f + x2)));
    // float b = 135135.0f + x2 * (62370.0f + x2 * (3150.0f + x2 * 28.0f));
    // float a = x * (10395.0f + x2 * (1260.0f + x2 * 21.0f));
    // float b = 10395.0f + x2 * (4725.0f + x2 * (210.0f + x2));
    float a = x * (945.0f + x2 * (105.0f + x2));
    float b = 945.0f + x2 * (420.0f + x2 * 15.0f);
    return a / b;
}

static float fast_atanh(float x)
{
    float x2 = x * x;
    // float a = x * (-15015.0f + x2 * (19250.0f + x2 * (-5943.0f + x2 * 256.0f)));
    // float b = (-15015.0f + x2 * (24255.0f + x2 * (-11025.0f + x2 * 1225.0f)));
    // float a = x * (-1155.0f + x2 * (1190.0f + x2 * -231.0f));
    // float b = (-1155.0f + x2 * (1575.0f + x2 * (-525.0f + x2 * 25.0f)));
    float a = x * (945.0f + x2 * (-735.0f + x2 * 64.0f));
    float b = (945.0f + x2 * (-1050.0f + x2 * 225.0f));
    return a / b;
}
