/*
 * encoder.c - see encoder.h.
 */
#include "encoder.h"

#include "hardware/pio.h"
#include "pico/sync.h"

#include "quadrature_encoder.pio.h"

static const uint k_a_pin[ENCODER_COUNT] = {
    [ENCODER_PORT] = ENCODER_PORT_A_PIN,
    [ENCODER_STBD] = ENCODER_STBD_A_PIN,
};

static PIO           s_pio;
static uint          s_sm[ENCODER_COUNT];
static bool          s_ready;
static critical_section_t s_lock;   /* FIFO drain + read must not interleave */

bool encoder_init(void)
{
    if (s_ready) {
        return true;
    }

    /* The program uses computed jumps, so it must load at offset 0. Find a
     * block where that is free and that still has two unused SMs. */
    for (uint i = 0; i < NUM_PIOS; i++) {
        PIO pio = pio_get_instance(i);
        if (!pio_can_add_program(pio, &quadrature_encoder_program)) {
            continue;
        }
        int sm0 = pio_claim_unused_sm(pio, false);
        if (sm0 < 0) {
            continue;
        }
        int sm1 = pio_claim_unused_sm(pio, false);
        if (sm1 < 0) {
            pio_sm_unclaim(pio, (uint)sm0);
            continue;
        }
        pio_add_program(pio, &quadrature_encoder_program);   /* lands at 0 (.origin 0) */

        s_pio = pio;
        s_sm[ENCODER_PORT] = (uint)sm0;
        s_sm[ENCODER_STBD] = (uint)sm1;
        for (int id = 0; id < ENCODER_COUNT; id++) {
            /* max_step_rate 0 = SM at full clock */
            quadrature_encoder_program_init(s_pio, s_sm[id], k_a_pin[id], 0);
        }
        critical_section_init(&s_lock);
        s_ready = true;
        return true;
    }
    return false;
}

int32_t encoder_get_count(encoder_id_t id)
{
    if (!s_ready || (unsigned)id >= ENCODER_COUNT) {
        return 0;
    }
    critical_section_enter_blocking(&s_lock);
    int32_t raw = quadrature_encoder_get_count(s_pio, s_sm[id]);
    critical_section_exit(&s_lock);
    return -raw;   /* program counts + when B leads; we want + when A leads */
}
