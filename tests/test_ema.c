#include <assert.h>
#include<math.h>
#include "ema.h"
#include<stddef.h>

static void test_ema_init_and_update(void) {
    EMA_t ema;
    float filtered_value;

    //test initialization with valid alpha of 0.2
    assert(EMA_Init(&ema, 0.2f) == true);
    assert(ema.alpha == 0.2f);
    assert(ema.initialized == false);

    //test update with first measurement of 60
    assert(EMA_Update(&ema, 60.0f, &filtered_value) == true);
    assert(filtered_value == 60.0f);
    assert(ema.initialized == true);

    //test update with subsequent measurements 90
    assert(EMA_Update(&ema, 90.0f, &filtered_value) == true);
    assert(fabs(filtered_value - 66.0f) < 1e-6f); // EMA = 0.2 * 90 + 0.8 * 60 = 66

    assert(EMA_Update(&ema, 30.0f, &filtered_value) == true);
    assert(fabs(filtered_value - 58.8f) < 1e-6f); // EMA = 0.2 * 30 + 0.8 * 66 = 58.8
}

static void test_ema_reset(void) {
    EMA_t ema;
    float filtered_value;

    assert(EMA_Init(&ema, 0.2f) == true);
    assert(EMA_Update(&ema, 60.0f, &filtered_value) == true);
    assert(filtered_value == 60.0f);

    // Reset the EMA
    EMA_Reset(&ema);
    assert(ema.alpha == 0.2f); // alpha should remain unchanged
    assert(ema.initialized == false);
    assert(ema.value == 0.0f);

    // Update after reset should treat the next measurement as the first
    assert(EMA_Update(&ema, 90.0f, &filtered_value) == true);
    assert(filtered_value == 90.0f);
}

static void test_ema_invalid_args(void) {
    EMA_t ema;
    float filtered_value;

    // test invalid alpha values
    assert(EMA_Init(&ema, -0.1f) == false); //Negative alpha
    assert(EMA_Init(&ema, 0.0f) == false); //Zero alpha
    assert(EMA_Init(&ema, 1.1f) == false); //Alpha greater than 1

    // test NULL pointers
    assert(EMA_Init(NULL, 0.5f) == false);
    assert(EMA_Update(NULL, 50.0f, &filtered_value) == false);
    assert(EMA_Update(&ema, 50.0f, NULL) == false);

    assert(EMA_Init(&ema, NAN) == false);
    assert(EMA_Init(&ema, INFINITY) == false);

    assert(EMA_Init(&ema, 0.2f));
    assert(EMA_Update(&ema, 60.0f, &filtered_value));

    assert(!EMA_Update(&ema, NAN, &filtered_value));
    assert(!EMA_Update(&ema, INFINITY, &filtered_value));

    assert(ema.value == 60.0f);
}

static void test_ema_convergence(void) {
    EMA_t ema;
    float filtered_value;

    assert(EMA_Init(&ema, 0.2f) == true);
    assert(EMA_Update(&ema, 0.0f, &filtered_value) == true);

    // Feed a series of measurements that converge to 90
    for (int i = 0; i < 50; ++i) {
        assert(EMA_Update(&ema, 90.0f, &filtered_value) == true);
    }

    // The filtered value should be close to 90 after several updates
    assert(fabs(filtered_value - 90.0f) < 0.01f);
}

int main(void) {
    test_ema_init_and_update();
    test_ema_reset();
    test_ema_invalid_args();
    test_ema_convergence();
    return 0;
}