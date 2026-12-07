/*
 * Host runner for the XC FDIR bench (xc/tests/test_fdir_bench.xc):
 * watchdog timeout, thermal model heating, and limit clamping.
 */

#include <stdio.h>
#include <stdbool.h>

bool run_fdir_bench(void);

int main(void) {
    printf("Running test_fdir_bench... ");
    if (!run_fdir_bench()) {
        printf("FAILED\n");
        return 1;
    }
    printf("PASSED\n");
    return 0;
}
