// host-test stub for the mbedtls SHA-256 API. It is a small deterministic
// digest rather than real SHA-256: the tests only need hashing to distinguish
// different PINs and to reproduce a stored hash, not interoperate with mbedtls.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    uint8_t state[32];
} mbedtls_sha256_context;

static inline void mbedtls_sha256_init(mbedtls_sha256_context *ctx) {
    memset(ctx, 0, sizeof(*ctx));
}

static inline int mbedtls_sha256_starts(mbedtls_sha256_context *ctx, int is224) {
    (void)is224;
    memset(ctx->state, 0, sizeof(ctx->state));
    return 0;
}

static inline int mbedtls_sha256_update(mbedtls_sha256_context *ctx,
                                        const unsigned char *data, size_t len) {
    for (size_t i = 0; i < len; i++) {
        ctx->state[i % 32] = (uint8_t)(ctx->state[i % 32]
            + data[i] + (uint8_t)(i * 31U));
    }
    return 0;
}

static inline int mbedtls_sha256_finish(mbedtls_sha256_context *ctx,
                                        unsigned char output[32]) {
    for (size_t i = 0; i < 32; i++) {
        uint8_t v = ctx->state[i];
        v ^= (uint8_t)(v >> 3);
        v = (uint8_t)(v * 7U + (uint8_t)i);
        output[i] = v;
    }
    return 0;
}

static inline void mbedtls_sha256_free(mbedtls_sha256_context *ctx) {
    (void)ctx;
}
