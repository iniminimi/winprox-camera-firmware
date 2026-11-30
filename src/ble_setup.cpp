#include "ble_setup.h"

#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "esp_random.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "mbedtls/base64.h"
#include "mbedtls/ecdh.h"
#include "mbedtls/ecdsa.h"
#include "mbedtls/ecp.h"
#include "mbedtls/gcm.h"
#include "mbedtls/sha256.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "setup";

static constexpr size_t kPubLen = 65;
static constexpr size_t kNonceLen = 16;
static constexpr size_t kIvLen = 12;
static constexpr size_t kTagLen = 16;
static constexpr size_t kMaxPlain = 128;
static constexpr size_t kMaxWrite = kPubLen + kIvLen + kTagLen + kMaxPlain;

static uint8_t s_priv[32];
static uint8_t s_pub[kPubLen];
static bool s_have_key = false;

static uint8_t s_nonce[kNonceLen];
static char s_status[24] = "idle";
static uint16_t s_status_handle = 0;
static bool s_running = false;
static bool s_synced = false;
static uint8_t s_own_addr_type = 0;
static ble_setup_wifi_cb s_on_wifi = nullptr;
static ble_setup_ticket_cb s_on_ticket = nullptr;

// 6f4e58xx-9c4a-4b1e-8f3d-0a1b2c3d4e5f, little endian.
#define WPX_UUID(b) BLE_UUID128_INIT(0x5f, 0x4e, 0x3d, 0x2c, 0x1b, 0x0a, 0x3d, 0x8f, \
                                     0x1e, 0x4b, 0x4a, 0x9c, (b), 0x58, 0x4e, 0x6f)
static const ble_uuid128_t kSvcUuid = WPX_UUID(0x01);
static const ble_uuid128_t kInfoUuid = WPX_UUID(0x02);
static const ble_uuid128_t kProvUuid = WPX_UUID(0x03);
static const ble_uuid128_t kStatusUuid = WPX_UUID(0x04);

enum { CHR_INFO = 1, CHR_PROV = 2, CHR_STATUS = 3 };

static int rng(void *, unsigned char *out, size_t len)
{
    esp_fill_random(out, len);
    return 0;
}

// ---------- identiteit ----------

bool cam_identity_init(void)
{
    nvs_handle_t h;
    if (nvs_open("camid", NVS_READWRITE, &h) != ESP_OK) {
        return false;
    }
    size_t priv_len = sizeof(s_priv);
    size_t pub_len = sizeof(s_pub);
    if (nvs_get_blob(h, "priv", s_priv, &priv_len) == ESP_OK && priv_len == sizeof(s_priv)
        && nvs_get_blob(h, "pub", s_pub, &pub_len) == ESP_OK && pub_len == sizeof(s_pub)) {
        nvs_close(h);
        s_have_key = true;
        return true;
    }

    mbedtls_ecp_group grp;
    mbedtls_mpi d;
    mbedtls_ecp_point q;
    mbedtls_ecp_group_init(&grp);
    mbedtls_mpi_init(&d);
    mbedtls_ecp_point_init(&q);
    size_t olen = 0;
    bool ok = mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_SECP256R1) == 0
        && mbedtls_ecp_gen_keypair(&grp, &d, &q, rng, nullptr) == 0
        && mbedtls_mpi_write_binary(&d, s_priv, sizeof(s_priv)) == 0
        && mbedtls_ecp_point_write_binary(&grp, &q, MBEDTLS_ECP_PF_UNCOMPRESSED, &olen, s_pub, sizeof(s_pub)) == 0
        && olen == kPubLen;
    mbedtls_ecp_point_free(&q);
    mbedtls_mpi_free(&d);
    mbedtls_ecp_group_free(&grp);

    ok = ok && nvs_set_blob(h, "priv", s_priv, sizeof(s_priv)) == ESP_OK
        && nvs_set_blob(h, "pub", s_pub, sizeof(s_pub)) == ESP_OK
        && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    s_have_key = ok;
    ESP_LOGI(TAG, "%s", ok ? "nieuw sleutelpaar" : "sleutelpaar mislukt");
    return ok;
}

const uint8_t *cam_public_key(void)
{
    return s_pub;
}

void cam_public_key_b64(char *out, size_t cap)
{
    size_t olen = 0;
    if (mbedtls_base64_encode(reinterpret_cast<unsigned char *>(out), cap, &olen, s_pub, sizeof(s_pub)) != 0) {
        out[0] = '\0';
    }
}

void cam_short_id(char *out, size_t cap)
{
    uint8_t hash[32];
    mbedtls_sha256(s_pub, sizeof(s_pub), hash, 0);
    snprintf(out, cap, "%02X%02X-%02X%02X", hash[0], hash[1], hash[2], hash[3]);
}

bool cam_sign_b64(const char *message, char *out, size_t cap)
{
    if (!s_have_key) {
        return false;
    }
    uint8_t hash[32];
    mbedtls_sha256(reinterpret_cast<const unsigned char *>(message), strlen(message), hash, 0);

    mbedtls_ecdsa_context ctx;
    mbedtls_ecdsa_init(&ctx);
    uint8_t sig[MBEDTLS_ECDSA_MAX_LEN];
    size_t sig_len = 0;
    size_t olen = 0;
    bool ok = mbedtls_ecp_read_key(MBEDTLS_ECP_DP_SECP256R1, &ctx, s_priv, sizeof(s_priv)) == 0
        && mbedtls_ecdsa_write_signature(&ctx, MBEDTLS_MD_SHA256, hash, sizeof(hash),
                                         sig, sizeof(sig), &sig_len, rng, nullptr) == 0
        && mbedtls_base64_encode(reinterpret_cast<unsigned char *>(out), cap, &olen, sig, sig_len) == 0;
    mbedtls_ecdsa_free(&ctx);
    return ok;
}

static bool load_pinned(uint8_t *screen)
{
    nvs_handle_t h;
    if (nvs_open("camid", NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t len = kPubLen;
    bool ok = nvs_get_blob(h, "screen", screen, &len) == ESP_OK && len == kPubLen;
    nvs_close(h);
    return ok;
}

static void store_pinned(const uint8_t *screen)
{
    nvs_handle_t h;
    if (nvs_open("camid", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_blob(h, "screen", screen, kPubLen);
    nvs_commit(h);
    nvs_close(h);
}

bool cam_is_enrolled(void)
{
    nvs_handle_t h;
    if (nvs_open("camid", NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    uint8_t v = 0;
    bool ok = nvs_get_u8(h, "enrolled", &v) == ESP_OK && v == 1;
    nvs_close(h);
    return ok;
}

void cam_set_enrolled(void)
{
    nvs_handle_t h;
    if (nvs_open("camid", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u8(h, "enrolled", 1);
    nvs_commit(h);
    nvs_close(h);
}

void cam_forget_setup(void)
{
    nvs_handle_t h;
    if (nvs_open("camid", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_erase_key(h, "screen");
    nvs_erase_key(h, "enrolled");
    nvs_commit(h);
    nvs_close(h);
}

// ---------- foto's ----------

static uint8_t s_photo_key[kPubLen];
static bool s_photo_key_loaded = false;

static bool load_photo_key(void)
{
    if (s_photo_key_loaded) {
        return true;
    }
    nvs_handle_t h;
    if (nvs_open("camid", NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t len = kPubLen;
    s_photo_key_loaded = nvs_get_blob(h, "photokey", s_photo_key, &len) == ESP_OK && len == kPubLen;
    nvs_close(h);
    return s_photo_key_loaded;
}

void cam_photo_key_set(const char *b64)
{
    uint8_t raw[kPubLen + 4];
    size_t olen = 0;
    if (mbedtls_base64_decode(raw, sizeof(raw), &olen, reinterpret_cast<const unsigned char *>(b64), strlen(b64)) != 0
        || olen != kPubLen || raw[0] != 0x04) {
        return;
    }
    if (load_photo_key() && memcmp(raw, s_photo_key, kPubLen) == 0) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open("camid", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_blob(h, "photokey", raw, kPubLen);
    nvs_commit(h);
    nvs_close(h);
    memcpy(s_photo_key, raw, kPubLen);
    s_photo_key_loaded = true;
    ESP_LOGI(TAG, "fotosleutel van WinProx bewaard");
}

bool cam_has_photo_key(void)
{
    return load_photo_key();
}

// Tijdelijke sleutel voor een reeks foto's. ECDH is traag (seconden met mbedTLS
// in PSRAM); de kaarttaak maakt hem op voorhand, de cameratask gebruikt hem.
static uint8_t s_eph_pub[kPubLen];
static uint8_t s_eph_key[32];
static int64_t s_eph_made = 0;      // esp_timer-tijd, 0 = geen
static portMUX_TYPE s_eph_lock = portMUX_INITIALIZER_UNLOCKED;

bool cam_seal_prepare(void)
{
    if (!load_photo_key()) {
        return false;
    }
    mbedtls_ecp_group grp;
    mbedtls_mpi d, z;
    mbedtls_ecp_point q, server;
    mbedtls_ecp_group_init(&grp);
    mbedtls_mpi_init(&d);
    mbedtls_mpi_init(&z);
    mbedtls_ecp_point_init(&q);
    mbedtls_ecp_point_init(&server);
    uint8_t pub[kPubLen];
    uint8_t shared[32 + 12];
    uint8_t key[32];
    size_t olen = 0;
    bool ok = mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_SECP256R1) == 0
        && mbedtls_ecp_gen_keypair(&grp, &d, &q, rng, nullptr) == 0
        && mbedtls_ecp_point_write_binary(&grp, &q, MBEDTLS_ECP_PF_UNCOMPRESSED, &olen, pub, kPubLen) == 0
        && olen == kPubLen
        && mbedtls_ecp_point_read_binary(&grp, &server, s_photo_key, kPubLen) == 0
        && mbedtls_ecdh_compute_shared(&grp, &z, &server, &d, rng, nullptr) == 0
        && mbedtls_mpi_write_binary(&z, shared, 32) == 0;
    mbedtls_ecp_point_free(&server);
    mbedtls_ecp_point_free(&q);
    mbedtls_mpi_free(&z);
    mbedtls_mpi_free(&d);
    mbedtls_ecp_group_free(&grp);
    if (ok) {
        memcpy(shared + 32, "wpx-photo-v1", 12);
        mbedtls_sha256(shared, sizeof(shared), key, 0);
        portENTER_CRITICAL(&s_eph_lock);
        memcpy(s_eph_pub, pub, kPubLen);
        memcpy(s_eph_key, key, sizeof(key));
        s_eph_made = esp_timer_get_time();
        portEXIT_CRITICAL(&s_eph_lock);
    }
    memset(shared, 0, sizeof(shared));
    memset(key, 0, sizeof(key));
    return ok;
}

bool cam_seal_ready(int64_t max_age_us)
{
    return s_eph_made != 0 && esp_timer_get_time() - s_eph_made < max_age_us;
}

uint8_t *cam_seal_photo(const uint8_t *jpeg, size_t len, size_t *out_len)
{
    if (s_eph_made == 0 && !cam_seal_prepare()) {
        return nullptr;
    }
    const size_t header = 4 + kPubLen + kIvLen + kTagLen;
    uint8_t *out = static_cast<uint8_t *>(heap_caps_malloc(header + len, MALLOC_CAP_SPIRAM));
    if (out == nullptr) {
        return nullptr;
    }
    uint8_t key[32];
    portENTER_CRITICAL(&s_eph_lock);
    memcpy(out + 4, s_eph_pub, kPubLen);
    memcpy(key, s_eph_key, sizeof(key));
    portEXIT_CRITICAL(&s_eph_lock);

    // Elke foto een eigen willekeurige IV; dezelfde tijdelijke sleutel binnen een reeks.
    memcpy(out, "WPX1", 4);
    uint8_t *iv = out + 4 + kPubLen;
    uint8_t *tag = iv + kIvLen;
    esp_fill_random(iv, kIvLen);
    mbedtls_gcm_context gcm;
    mbedtls_gcm_init(&gcm);
    bool ok = mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, key, 256) == 0
        && mbedtls_gcm_crypt_and_tag(&gcm, MBEDTLS_GCM_ENCRYPT, len, iv, kIvLen,
                                     reinterpret_cast<const unsigned char *>("WPX1"), 4,
                                     jpeg, out + header, kTagLen, tag) == 0;
    mbedtls_gcm_free(&gcm);
    memset(key, 0, sizeof(key));
    if (!ok) {
        free(out);
        return nullptr;
    }
    *out_len = header + len;
    return out;
}

// ---------- versleuteling ----------

static bool session_key(const uint8_t *screen_pub, uint8_t *key)
{
    mbedtls_ecp_group grp;
    mbedtls_ecp_point qp;
    mbedtls_mpi d;
    mbedtls_mpi z;
    mbedtls_ecp_group_init(&grp);
    mbedtls_ecp_point_init(&qp);
    mbedtls_mpi_init(&d);
    mbedtls_mpi_init(&z);
    uint8_t shared[32 + kNonceLen];
    bool ok = mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_SECP256R1) == 0
        && mbedtls_mpi_read_binary(&d, s_priv, sizeof(s_priv)) == 0
        && mbedtls_ecp_point_read_binary(&grp, &qp, screen_pub, kPubLen) == 0
        && mbedtls_ecp_check_pubkey(&grp, &qp) == 0
        && mbedtls_ecdh_compute_shared(&grp, &z, &qp, &d, rng, nullptr) == 0
        && mbedtls_mpi_write_binary(&z, shared, 32) == 0;
    if (ok) {
        memcpy(shared + 32, s_nonce, kNonceLen);
        mbedtls_sha256(shared, sizeof(shared), key, 0);
    }
    memset(shared, 0, sizeof(shared));
    mbedtls_mpi_free(&z);
    mbedtls_mpi_free(&d);
    mbedtls_ecp_point_free(&qp);
    mbedtls_ecp_group_free(&grp);
    return ok;
}

static bool open_message(const uint8_t *buf, size_t len, uint8_t *plain, size_t *plain_len)
{
    if (len < kPubLen + kIvLen + kTagLen + 2 || len > kMaxWrite) {
        return false;
    }
    const uint8_t *screen_pub = buf;
    const uint8_t *iv = buf + kPubLen;
    const uint8_t *tag = iv + kIvLen;
    const uint8_t *ct = tag + kTagLen;
    size_t ct_len = len - (kPubLen + kIvLen + kTagLen);

    uint8_t key[32];
    if (!session_key(screen_pub, key)) {
        return false;
    }
    mbedtls_gcm_context gcm;
    mbedtls_gcm_init(&gcm);
    bool ok = mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, key, 256) == 0
        && mbedtls_gcm_auth_decrypt(&gcm, ct_len, iv, kIvLen, s_nonce, kNonceLen,
                                    tag, kTagLen, ct, plain) == 0;
    mbedtls_gcm_free(&gcm);
    memset(key, 0, sizeof(key));
    if (ok) {
        plain[ct_len] = '\0';
        *plain_len = ct_len;
    }
    return ok;
}

static void handle_write(const uint8_t *buf, size_t len)
{
    uint8_t pinned[kPubLen];
    bool have_pin = load_pinned(pinned);
    if (have_pin && (len < kPubLen || memcmp(pinned, buf, kPubLen) != 0)) {
        ble_setup_status("err_screen");
        return;
    }

    uint8_t plain[kMaxPlain + 1];
    size_t plain_len = 0;
    if (!open_message(buf, len, plain, &plain_len)) {
        ble_setup_status("err_auth");
        return;
    }

    if (plain[0] == 'W') {
        const char *ssid = reinterpret_cast<const char *>(plain + 1);
        size_t ssid_len = strnlen(ssid, plain_len - 1);
        const char *pass = ssid + ssid_len + 1;
        size_t pass_len = ssid_len + 2 <= plain_len ? strnlen(pass, plain_len - ssid_len - 2) : 0;
        if (ssid_len < 1 || ssid_len > 32 || pass_len < 8 || pass_len > 63) {
            ble_setup_status("err_auth");
        } else {
            if (!have_pin) {
                store_pinned(buf);
            }
            ESP_LOGI(TAG, "wifi ontvangen voor %s", ssid);
            if (s_on_wifi != nullptr) {
                s_on_wifi(ssid, pass);
            }
        }
    } else if (plain[0] == 'T' && have_pin) {
        const char *ticket = reinterpret_cast<const char *>(plain + 1);
        if (strncmp(ticket, "wptkt_", 6) == 0 && s_on_ticket != nullptr) {
            ESP_LOGI(TAG, "ticket ontvangen");
            s_on_ticket(ticket);
        }
    } else {
        ble_setup_status("err_screen");
    }
    memset(plain, 0, sizeof(plain));
}

// ---------- GATT ----------

static int access_cb(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void) conn;
    (void) attr;
    int which = static_cast<int>(reinterpret_cast<intptr_t>(arg));
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        if (which == CHR_INFO) {
            uint8_t info[kPubLen + kNonceLen];
            memcpy(info, s_pub, kPubLen);
            memcpy(info + kPubLen, s_nonce, kNonceLen);
            return os_mbuf_append(ctxt->om, info, sizeof(info)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (which == CHR_STATUS) {
            return os_mbuf_append(ctxt->om, s_status, strlen(s_status)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        return BLE_ATT_ERR_UNLIKELY;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR && which == CHR_PROV) {
        uint8_t buf[kMaxWrite];
        uint16_t len = 0;
        if (OS_MBUF_PKTLEN(ctxt->om) > sizeof(buf)) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len) != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }
        handle_write(buf, len);
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_chr_def kChrs[] = {
    {.uuid = &kInfoUuid.u, .access_cb = access_cb, .arg = reinterpret_cast<void *>(CHR_INFO),
     .flags = BLE_GATT_CHR_F_READ},
    {.uuid = &kProvUuid.u, .access_cb = access_cb, .arg = reinterpret_cast<void *>(CHR_PROV),
     .flags = BLE_GATT_CHR_F_WRITE},
    {.uuid = &kStatusUuid.u, .access_cb = access_cb, .arg = reinterpret_cast<void *>(CHR_STATUS),
     .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY, .val_handle = &s_status_handle},
    {},
};

static const struct ble_gatt_svc_def kSvcs[] = {
    {.type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &kSvcUuid.u, .characteristics = kChrs},
    {},
};

// ---------- GAP ----------

static int gap_event(struct ble_gap_event *event, void *arg);

static void advertise(void)
{
    if (!s_running || !s_synced) {
        return;
    }
    struct ble_hs_adv_fields fields = {};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = &kSvcUuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    ble_gap_adv_set_fields(&fields);

    struct ble_hs_adv_fields rsp = {};
    const char *name = ble_svc_gap_device_name();
    rsp.name = reinterpret_cast<const uint8_t *>(name);
    rsp.name_len = strlen(name);
    rsp.name_is_complete = 1;
    ble_gap_adv_rsp_set_fields(&rsp);

    struct ble_gap_adv_params params = {};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    ble_gap_adv_start(s_own_addr_type, nullptr, BLE_HS_FOREVER, &params, gap_event, nullptr);
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void) arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            esp_fill_random(s_nonce, sizeof(s_nonce));
            strcpy(s_status, "idle");       // geen status van een vorige sessie
            ESP_LOGI(TAG, "scherm verbonden");
        } else {
            advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
    case BLE_GAP_EVENT_ADV_COMPLETE:
        esp_fill_random(s_nonce, sizeof(s_nonce));
        advertise();
        break;
    default:
        break;
    }
    return 0;
}

static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s_own_addr_type);
    s_synced = true;
    advertise();
}

static void host_task(void *)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_setup_start(ble_setup_wifi_cb on_wifi, ble_setup_ticket_cb on_ticket)
{
    s_on_wifi = on_wifi;
    s_on_ticket = on_ticket;
    if (s_running || !s_have_key) {
        return;
    }
    if (nimble_port_init() != ESP_OK) {
        ESP_LOGE(TAG, "bluetooth start mislukt");
        return;
    }
    esp_fill_random(s_nonce, sizeof(s_nonce));
    ble_hs_cfg.sync_cb = on_sync;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_gatts_count_cfg(kSvcs);
    ble_gatts_add_svcs(kSvcs);
    ble_svc_gap_device_name_set("WinProx-Cam");
    s_running = true;
    s_synced = false;
    nimble_port_freertos_init(host_task);
    char id[12];
    cam_short_id(id, sizeof(id));
    ESP_LOGI(TAG, "bluetooth aan, camera %s", id);
}

void ble_setup_status(const char *status)
{
    strncpy(s_status, status, sizeof(s_status) - 1);
    s_status[sizeof(s_status) - 1] = '\0';
    if (s_running && s_status_handle != 0) {
        ble_gatts_chr_updated(s_status_handle);
    }
    ESP_LOGI(TAG, "status %s", s_status);
}

void ble_setup_stop(void)
{
    if (!s_running) {
        return;
    }
    s_running = false;
    s_synced = false;
    if (nimble_port_stop() == 0) {
        nimble_port_deinit();
    }
    ESP_LOGI(TAG, "bluetooth uit");
}

bool ble_setup_running(void)
{
    return s_running;
}
