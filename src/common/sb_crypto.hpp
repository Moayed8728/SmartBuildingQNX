#ifndef SB_CRYPTO_H
#define SB_CRYPTO_H
#include <stdint.h>
#include <stddef.h>

enum { SB_ROLE_NONE = 0, SB_ROLE_EDGE = 1, SB_ROLE_TELEMETRY = 2,
       SB_ROLE_HARNESS = 3, SB_ROLE_BROKER = 4 };

void sb_hmac_sha256(const uint8_t *key, size_t klen, const void *msg, size_t mlen, uint8_t out[32]);
int  sb_mac_equal(const uint8_t a[32], const uint8_t b[32]);
int  sb_crypto_selftest(void);
const char *sb_key_for_role(int role, size_t *len);

#endif
