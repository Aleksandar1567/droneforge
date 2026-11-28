#ifndef MINITEST_H
#define MINITEST_H

/* Tiny test framework: TEST(name){...}  CHECK(cond)  CHECK_NEAR(a,b,tol)  RUN_TEST(name)  TEST_MAIN_END() */
#include <stdio.h>
#include <math.h>

static int mt_failures = 0;
static int mt_tests = 0;

#define TEST(name) static void name(void)

#define CHECK(cond) do { \
    if (!(cond)) { printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); mt_failures++; return; } \
} while (0)

#define CHECK_NEAR(a, b, tol) do { \
    double mt_a = (double)(a), mt_b = (double)(b), mt_t = (double)(tol); \
    if (!(fabs(mt_a - mt_b) <= mt_t)) { \
        printf("    FAIL %s:%d: %s ~= %s  (got %.6g vs %.6g, tol %.3g)\n", \
               __FILE__, __LINE__, #a, #b, mt_a, mt_b, mt_t); \
        mt_failures++; return; } \
} while (0)

#define RUN_TEST(name) do { \
    int mt_before = mt_failures; mt_tests++; \
    name(); \
    if (mt_failures == mt_before) printf("  [ ok ] %s\n", #name); \
    else printf("  [FAIL] %s\n", #name); \
} while (0)

#define TEST_MAIN_END() do { \
    printf("  %d tests, %d failed\n", mt_tests, mt_failures); \
    return mt_failures ? 1 : 0; \
} while (0)

#endif
