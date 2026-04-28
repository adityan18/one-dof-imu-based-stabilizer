#include <stdio.h>
#include <stdlib.h>

int test_process_raw();
int test_pwm_mid();

int main(void)
{
    int failures = 0;

    failures += test_process_raw();
    failures += test_pwm_mid();

    if (failures == 0)
    {
        printf("ALL TESTS PASSED\n");
        return 0;
    }
    else
    {
        printf("%d TEST(S) FAILED\n", failures);
        return 1;
    }
}
