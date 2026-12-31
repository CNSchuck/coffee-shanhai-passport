#include "dot_adv.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    // v5.22 regression: Midea advertiser from the 2026-12-28 log.
    const uint8_t midea[] = {0xa8, 0x06, 0x01, 0x01, 0x00, 0x32,
                             0x80, 0x32, 0xa2, 0x2d, 0xc1, 0x9c, 0x00};
    assert(dot_adv_mfg_type_bytes(midea, sizeof(midea)));
    assert(!dot_adv_mfg_verified(midea, sizeof(midea),
                                 TIMEMORE_COMPANY_ID));
    // Even with a hypothetical company id, Midea's id must not match.
    assert(!dot_adv_mfg_verified(midea, sizeof(midea), 0x1234));

    // Real DOT captured 2026-12-28: mfg=ffff0101, name='', FFF0.
    const uint8_t real_dot[] = {0xff, 0xff, 0x01, 0x01};
    assert(dot_adv_mfg_verified(real_dot, sizeof(real_dot),
                                TIMEMORE_COMPANY_ID));
    assert(TIMEMORE_COMPANY_ID == 0xFFFF);

    // Verified shape: company id little-endian + broadcast + device.
    const uint8_t dot[] = {0x34, 0x12, 0x02, 0x01};
    assert(dot_adv_mfg_verified(dot, sizeof(dot), 0x1234));
    assert(!dot_adv_mfg_verified(dot, sizeof(dot), 0x3412));
    const uint8_t wrong_type[] = {0x34, 0x12, 0x02, 0x02};
    assert(!dot_adv_mfg_verified(wrong_type, sizeof(wrong_type), 0x1234));
    assert(!dot_adv_mfg_verified(dot, 3, 0x1234));
    assert(!dot_adv_mfg_verified(NULL, 4, 0x1234));

    // No-company-id shape is diagnostic only.
    const uint8_t bare[] = {0x02, 0x01, 0xaa};
    assert(dot_adv_mfg_type_bytes(bare, sizeof(bare)));
    assert(!dot_adv_mfg_verified(bare, sizeof(bare), 0x1234));

    puts("test_dot_adv: PASS");
    return 0;
}
