
#include <assert.h>
#include "encoder.h"
#include "mock_qei_sync.h"

extern TIM_TypeDef mock_tim_ports[4];

static void test_encoder_init_and_update(void) {
    Encoder_t encoder;
    TIM_HandleTypeDef htim = { .Instance = &mock_tim_ports[0] };

    // Initialize the encoder
    TestQEI_Reset();
    assert(Encoder_Init(&encoder, &htim) == true);
    assert(encoder.htim == &htim);
    assert(encoder.last_count == 0);
    assert(encoder.omega_deg_s == 0.0f);
    assert(encoder.total_counts == 0);

    // Set initial count to 100
    TestQEI_SetCount(htim.Instance, 100);
    assert(Encoder_Update(&encoder, 0.1f) == true);
    assert(encoder.last_count == 100);
    assert(encoder.total_counts == 100);
    assert(encoder.omega_deg_s > 0.0f);

    // Simulate a forward movement of 50 counts
    TestQEI_SetCount(htim.Instance, 150);
    assert(Encoder_Update(&encoder, 0.1f) == true);
    assert(encoder.last_count == 150);
    assert(encoder.total_counts == 150);
    assert(encoder.omega_deg_s > 0.0f);

    // Simulate a backward movement of 30 counts
    TestQEI_SetCount(htim.Instance, 120);
    assert(Encoder_Update(&encoder, 0.1f) == true);
    assert(encoder.last_count == 120);
    assert(encoder.total_counts == 120);
    assert(encoder.omega_deg_s < 0.0f);
}
static void test_encoder_wraparound_overflow(void) {
    Encoder_t encoder;
    TIM_HandleTypeDef htim = { .Instance = &mock_tim_ports[0] };

    TestQEI_Reset();
    assert(Encoder_Init(&encoder, &htim));

    TestQEI_SetCount(htim.Instance, 65535);
    assert(Encoder_Update(&encoder, 0.1f));
    assert(encoder.total_counts == -1);

    TestQEI_SetCount(htim.Instance, 0);
    assert(Encoder_Update(&encoder, 0.1f));
    assert(encoder.total_counts == 0);
    assert(encoder.omega_deg_s > 0.0f);
    }
int main(void) {
    test_encoder_init_and_update();
    test_encoder_wraparound_overflow();
    return 0;
}