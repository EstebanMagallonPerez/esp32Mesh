#include "MeshCrypto.h"

#include <esp_random.h>
#include <mbedtls/gcm.h>

#include <string.h>

namespace {

const uint8_t NETWORK_KEY[32] = {
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x04
};

uint8_t noncePrefix[8];
uint32_t nonceCounter = 0;

bool generateNonce(uint8_t* nonce) {
    if (nonceCounter == UINT32_MAX)
        return false;

    memcpy(nonce, noncePrefix, sizeof(noncePrefix));
    uint32_t counter = nonceCounter++;
    memcpy(nonce + sizeof(noncePrefix), &counter, sizeof(counter));
    return true;
}

int prepareContext(mbedtls_gcm_context* ctx) {
    mbedtls_gcm_init(ctx);
    return mbedtls_gcm_setkey(
        ctx,
        MBEDTLS_CIPHER_ID_AES,
        NETWORK_KEY,
        256
    );
}

}

void initializeEncryption() {
    esp_fill_random(noncePrefix, sizeof(noncePrefix));
    nonceCounter = 0;
}

bool encryptMessage(
    const NetworkMessage& message,
    EncryptedPacket& packet
) {
    if (message.length > MAX_PAYLOAD || !generateNonce(packet.nonce))
        return false;

    mbedtls_gcm_context ctx;
    int result = prepareContext(&ctx);

    if (result == 0) {
        result = mbedtls_gcm_crypt_and_tag(
            &ctx,
            MBEDTLS_GCM_ENCRYPT,
            sizeof(NetworkMessage),
            packet.nonce,
            sizeof(packet.nonce),
            nullptr,
            0,
            reinterpret_cast<const uint8_t*>(&message),
            packet.ciphertext,
            sizeof(packet.tag),
            packet.tag
        );
    }

    mbedtls_gcm_free(&ctx);
    return result == 0;
}

bool decryptMessage(
    const EncryptedPacket& packet,
    NetworkMessage& message
) {
    mbedtls_gcm_context ctx;
    int result = prepareContext(&ctx);

    if (result == 0) {
        result = mbedtls_gcm_auth_decrypt(
            &ctx,
            sizeof(NetworkMessage),
            packet.nonce,
            sizeof(packet.nonce),
            nullptr,
            0,
            packet.tag,
            sizeof(packet.tag),
            packet.ciphertext,
            reinterpret_cast<uint8_t*>(&message)
        );
    }

    mbedtls_gcm_free(&ctx);
    return result == 0 && message.length <= MAX_PAYLOAD;
}
