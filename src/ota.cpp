#include "ota.h"

#include "ota_pubkey.h"

#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/base64.h"
#include "mbedtls/pk.h"
#include "mbedtls/sha256.h"
#include "nvs.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <time.h>

volatile bool ota_camera_hold = false;

namespace {

constexpr char TAG[] = "ota";
constexpr char kVariant[] = "camera";
constexpr char kProject[] = "winprox-camera";
constexpr char kNvs[] = "wpxota";
constexpr int kMaxTries = 3;                                   // dezelfde versie hooguit 3 keer
constexpr int64_t kRetryUs = 10LL * 60 * 1000000;              // na een mislukte poging
constexpr int64_t kVerifyTimeoutUs = 60LL * 60 * 1000000;      // geen statuscheck 200: terug
constexpr int64_t kHoldWaitUs = 5LL * 1000000;                 // cameratask laten stoppen

struct Offer {
    bool present = false;
    char version[33] = {};
    char variant[16] = {};
    char url[512] = {};
    uint32_t size = 0;
    char sha256[65] = {};
    char sig[200] = {};
};

bool capable = false;          // OTA-indeling en we draaien uit ota_x
bool pending = false;          // nieuw beeld, nog niet geldig verklaard
int64_t pending_since = 0;
bool busy = false;
bool paused = false;
char result[96] = {};          // te melden in de volgende statuscheck
char sent_result[96] = {};
Offer offer;
int win_from = 2 * 60;
int win_until = 5 * 60;
int64_t last_fail = 0;

// ---------- NVS ----------

void nvs_get(const char *key, char *out, size_t cap) {
    out[0] = '\0';
    nvs_handle_t h;
    if (nvs_open(kNvs, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    size_t len = cap;
    if (nvs_get_str(h, key, out, &len) != ESP_OK) {
        out[0] = '\0';
    }
    nvs_close(h);
}

void nvs_put(const char *key, const char *value) {
    nvs_handle_t h;
    if (nvs_open(kNvs, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    if (value == nullptr || value[0] == '\0') {
        nvs_erase_key(h, key);
    } else {
        nvs_set_str(h, key, value);
    }
    nvs_commit(h);
    nvs_close(h);
}

void set_result(const char *fmt, const char *a, const char *b = "") {
    snprintf(result, sizeof(result), fmt, a, b);
    nvs_put("res", result);
    ESP_LOGI(TAG, "resultaat %s", result);
}

void count_failure(const char *version) {
    char ver[33];
    char n[8];
    nvs_get("fail_ver", ver, sizeof(ver));
    nvs_get("fail_n", n, sizeof(n));
    int count = strcmp(ver, version) == 0 ? atoi(n) : 0;
    snprintf(n, sizeof(n), "%d", count + 1);
    nvs_put("fail_ver", version);
    nvs_put("fail_n", n);
}

int failures_for(const char *version) {
    char ver[33];
    char n[8];
    nvs_get("fail_ver", ver, sizeof(ver));
    nvs_get("fail_n", n, sizeof(n));
    return strcmp(ver, version) == 0 ? atoi(n) : 0;
}

// ---------- JSON (plat, zoals de server het stuurt) ----------

// Begin van het object "key":{...}, of nullptr. end = de sluitende }.
const char *json_obj(const char *body, const char *key, const char **end) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\":{", key);
    const char *m = strstr(body, pat);
    if (m == nullptr) {
        return nullptr;
    }
    m += strlen(pat);
    const char *e = strchr(m, '}');
    if (e == nullptr) {
        return nullptr;
    }
    *end = e;
    return m;
}

bool json_str_in(const char *obj, const char *end, const char *key, char *out, size_t cap) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\":\"", key);
    const char *m = strstr(obj, pat);
    out[0] = '\0';
    if (m == nullptr || m >= end || cap == 0) {
        return false;
    }
    m += strlen(pat);
    size_t i = 0;
    while (*m != '\0' && *m != '"' && i + 1 < cap) {
        if (*m == '\\' && m[1] != '\0') {   // "\/" van Laravel
            m++;
        }
        out[i++] = *m++;
    }
    out[i] = '\0';
    // Te lang voor de buffer: liever niets dan een afgekapte waarde.
    if (*m != '"') {
        out[0] = '\0';
        return false;
    }
    return i > 0;
}

long long json_num_in(const char *obj, const char *end, const char *key) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *m = strstr(obj, pat);
    if (m == nullptr || m >= end) {
        return 0;
    }
    return strtoll(m + strlen(pat), nullptr, 10);
}

int parse_hhmm(const char *s) {
    if (strlen(s) < 5 || s[2] != ':') {
        return -1;
    }
    const int h = atoi(s);
    const int m = atoi(s + 3);
    return h >= 0 && h < 24 && m >= 0 && m < 60 ? h * 60 + m : -1;
}

// ---------- controle ----------

bool in_window() {
    const time_t now = time(nullptr);
    if (now <= 1700000000) {
        return false;   // klok nog niet gezet
    }
    struct tm lt;
    localtime_r(&now, &lt);
    const int m = lt.tm_hour * 60 + lt.tm_min;
    if (win_from == win_until) {
        return false;
    }
    if (win_from < win_until) {
        return m >= win_from && m < win_until;
    }
    return m >= win_from || m < win_until;   // over middernacht
}

bool hex_to_bytes(const char *hex, uint8_t *out, size_t n) {
    if (strlen(hex) != n * 2) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        char b[3] = {hex[2 * i], hex[2 * i + 1], 0};
        char *e = nullptr;
        out[i] = static_cast<uint8_t>(strtoul(b, &e, 16));
        if (e != b + 2) {
            return false;
        }
    }
    return true;
}

bool verify_signature(const uint8_t hash[32], const char *sig_b64) {
    uint8_t sig[128];
    size_t sig_len = 0;
    if (mbedtls_base64_decode(sig, sizeof(sig), &sig_len, reinterpret_cast<const unsigned char *>(sig_b64),
                              strlen(sig_b64)) != 0) {
        return false;
    }
    mbedtls_pk_context pk;
    mbedtls_pk_init(&pk);
    const bool ok = mbedtls_pk_parse_public_key(&pk, reinterpret_cast<const unsigned char *>(OTA_PUBKEY_PEM),
                                                sizeof(OTA_PUBKEY_PEM)) == 0
                    && mbedtls_pk_can_do(&pk, MBEDTLS_PK_ECKEY)
                    && mbedtls_pk_verify(&pk, MBEDTLS_MD_SHA256, hash, 32, sig, sig_len) == 0;
    mbedtls_pk_free(&pk);
    return ok;
}

const esp_partition_t *other_slot() {
    return capable ? esp_ota_get_next_update_partition(nullptr) : nullptr;
}

// Terug naar de andere plaats (opdracht van de superuser), als die geldig is.
void do_rollback(const char *from) {
    const esp_partition_t *other = other_slot();
    if (other == nullptr) {
        set_result("rollback_refused:%s:%s", from, "no_ota");
        return;
    }
    esp_ota_img_states_t st;
    if (esp_ota_get_state_partition(other, &st) == ESP_OK
        && (st == ESP_OTA_IMG_INVALID || st == ESP_OTA_IMG_ABORTED)) {
        set_result("rollback_refused:%s:%s", from, "invalid");
        return;
    }
    esp_app_desc_t desc;
    if (esp_ota_get_partition_description(other, &desc) != ESP_OK || strcmp(desc.project_name, kProject) != 0) {
        set_result("rollback_refused:%s:%s", from, "no_image");
        return;
    }
    if (esp_ota_set_boot_partition(other) != ESP_OK) {
        set_result("rollback_refused:%s:%s", from, "verify");
        return;
    }
    nvs_put("try_ver", "");
    set_result("rollback:%s:%s", from, desc.version);
    ESP_LOGW(TAG, "terug naar %s (%s), herstart", other->label, desc.version);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

// Download + controle. nullptr = gelukt, anders de reden.
const char *download_and_verify(const Offer &o, const esp_partition_t *part, const char *mac, const char *key) {
    uint8_t want[32];
    if (!hex_to_bytes(o.sha256, want, 32)) {
        return "bad_sha256";
    }
    if (o.size == 0 || o.size > part->size) {
        return "bad_size";
    }

    esp_http_client_config_t config = {};
    config.url = o.url;
    config.method = HTTP_METHOD_GET;
    config.timeout_ms = 20000;
    config.buffer_size = 4096;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        return "http_begin";
    }
    // WinProx geeft het beeld alleen aan deze camera: sleutel + MAC + ondertekende url.
    esp_http_client_set_header(client, "X-WinProx-Camera-Key", key);
    esp_http_client_set_header(client, "X-WinProx-Mac", mac);
    if (esp_http_client_open(client, 0) != ESP_OK) {
        esp_http_client_cleanup(client);
        return "http_open";
    }
    const int64_t len = esp_http_client_fetch_headers(client);
    const int code = esp_http_client_get_status_code(client);
    if (code != 200) {
        static char reason[16];
        snprintf(reason, sizeof(reason), "http_%d", code);
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return reason;
    }
    if (len > 0 && static_cast<uint32_t>(len) != o.size) {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return "size_mismatch";
    }

    esp_ota_handle_t h = 0;
    if (esp_ota_begin(part, o.size, &h) != ESP_OK) {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return "ota_begin";
    }
    constexpr size_t kBuf = 4096;
    auto *buf = static_cast<uint8_t *>(heap_caps_malloc(kBuf, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (buf == nullptr) {
        buf = static_cast<uint8_t *>(heap_caps_malloc(kBuf, MALLOC_CAP_SPIRAM));
    }
    if (buf == nullptr) {
        esp_ota_abort(h);
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return "no_mem";
    }

    mbedtls_sha256_context sha;
    mbedtls_sha256_init(&sha);
    mbedtls_sha256_starts(&sha, 0);
    uint32_t got = 0;
    int64_t last_log = 0;
    const char *err = nullptr;
    while (got < o.size) {
        const int want_n = static_cast<int>(o.size - got < kBuf ? o.size - got : kBuf);
        const int n = esp_http_client_read(client, reinterpret_cast<char *>(buf), want_n);
        if (n <= 0) {
            err = "stream";
            break;
        }
        mbedtls_sha256_update(&sha, buf, n);
        if (esp_ota_write(h, buf, n) != ESP_OK) {
            err = "ota_write";
            break;
        }
        got += n;
        if (esp_timer_get_time() - last_log > 5000000) {
            last_log = esp_timer_get_time();
            ESP_LOGI(TAG, "%u/%u", static_cast<unsigned>(got), static_cast<unsigned>(o.size));
        }
    }
    esp_http_client_close(client);
    esp_http_client_cleanup(client);
    heap_caps_free(buf);
    uint8_t hash[32];
    mbedtls_sha256_finish(&sha, hash);
    mbedtls_sha256_free(&sha);

    if (err != nullptr) {
        esp_ota_abort(h);
        return err;
    }
    if (esp_ota_end(h) != ESP_OK) {          // beeldcontrole (checksum + ingebouwde sha256)
        return "image_invalid";
    }
    if (memcmp(hash, want, 32) != 0) {
        return "sha256";
    }
    if (!verify_signature(hash, o.sig)) {
        return "signature";
    }
    esp_app_desc_t desc;
    if (esp_ota_get_partition_description(part, &desc) != ESP_OK) {
        return "no_desc";
    }
    if (strcmp(desc.project_name, kProject) != 0) {
        return "variant";
    }
    if (strcmp(desc.version, o.version) != 0) {
        return "version";
    }
    return nullptr;
}

}  // namespace

const char *ota_version() {
    return esp_app_get_description()->version;
}

bool ota_busy() {
    return busy;
}

void ota_pause() {
    paused = true;
    ESP_LOGI(TAG, "gepauzeerd tot de volgende herstart (toesteltest)");
}

void ota_boot() {
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
    capable = running != nullptr && next != nullptr && running->subtype >= ESP_PARTITION_SUBTYPE_APP_OTA_MIN
              && running->subtype <= ESP_PARTITION_SUBTYPE_APP_OTA_MAX;
    nvs_get("res", result, sizeof(result));

    esp_ota_img_states_t st;
    if (running != nullptr && esp_ota_get_state_partition(running, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) {
        pending = true;
        pending_since = esp_timer_get_time();
    }
    // Een update werd gestart. Draait die versie nu niet, dan keerde de bootloader terug
    // (crash of herstart vóór de eerste statuscheck 200).
    char try_ver[33];
    nvs_get("try_ver", try_ver, sizeof(try_ver));
    if (try_ver[0] != '\0' && strcmp(try_ver, ota_version()) != 0) {
        count_failure(try_ver);
        set_result("rolled_back:%s:%s", try_ver, "boot");
        nvs_put("try_ver", "");
    }
    ESP_LOGI(TAG, "plaats=%s variant=%s versie=%s ota=%d pending=%d", running ? running->label : "?", kVariant,
             ota_version(), capable ? 1 : 0, pending ? 1 : 0);
}

void ota_add_headers(esp_http_client_handle_t client) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_http_client_set_header(client, "X-WinProx-Firmware", ota_version());
    esp_http_client_set_header(client, "X-WinProx-Variant", kVariant);
    esp_http_client_set_header(client, "X-WinProx-Ota-Slot", running != nullptr ? running->label : "?");
    strcpy(sent_result, result);
    if (sent_result[0] != '\0') {
        esp_http_client_set_header(client, "X-WinProx-Ota-Result", sent_result);
    }
}

void ota_after_status(int status, const char *body, bool camera_alive) {
    if (status != 200 || body == nullptr) {
        return;
    }
    // Wat deze statuscheck meestuurde, is aangekomen.
    if (sent_result[0] != '\0' && strcmp(sent_result, result) == 0) {
        result[0] = '\0';
        nvs_put("res", "");
    }
    sent_result[0] = '\0';

    // Nieuwe versie: geldig na de eerste statuscheck 200, als de camera ook echt kijkt.
    if (pending && camera_alive && esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
        pending = false;
        nvs_put("try_ver", "");
        nvs_put("fail_ver", "");
        nvs_put("fail_n", "");
        set_result("ok:%s%s", ota_version());
    }

    const char *end = nullptr;
    const char *win = json_obj(body, "ota_window", &end);
    if (win != nullptr) {
        char hhmm[8];
        const int from = json_str_in(win, end, "from", hhmm, sizeof(hhmm)) ? parse_hhmm(hhmm) : -1;
        const int until = json_str_in(win, end, "until", hhmm, sizeof(hhmm)) ? parse_hhmm(hhmm) : -1;
        if (from >= 0 && until >= 0) {
            win_from = from;
            win_until = until;
        }
    }

    Offer next;
    const char *upd = json_obj(body, "update", &end);
    if (upd != nullptr) {
        next.present = json_str_in(upd, end, "version", next.version, sizeof(next.version))
                       && json_str_in(upd, end, "url", next.url, sizeof(next.url))
                       && json_str_in(upd, end, "sha256", next.sha256, sizeof(next.sha256))
                       && json_str_in(upd, end, "sig", next.sig, sizeof(next.sig));
        json_str_in(upd, end, "variant", next.variant, sizeof(next.variant));
        const long long size = json_num_in(upd, end, "size");
        next.size = size > 0 && size < 0x7fffffff ? static_cast<uint32_t>(size) : 0;
        if (!next.present) {
            ESP_LOGW(TAG, "update in het antwoord niet te lezen");
        }
    }
    if (!busy) {
        offer = next;
    }

    const char *cmd = json_obj(body, "ota_command", &end);
    if (cmd != nullptr) {
        char action[16];
        char from[33];
        if (json_str_in(cmd, end, "action", action, sizeof(action)) && strcmp(action, "rollback") == 0
            && json_str_in(cmd, end, "from", from, sizeof(from)) && strcmp(from, ota_version()) == 0) {
            do_rollback(from);
        }
    }
}

void ota_tick(const char *mac, const char *key) {
    // Pending verify: geen statuscheck 200 binnen de termijn → terug.
    if (pending && esp_timer_get_time() - pending_since > kVerifyTimeoutUs) {
        ESP_LOGW(TAG, "geen statuscheck 200 na de update, terug naar de vorige versie");
        count_failure(ota_version());
        set_result("rolled_back:%s:%s", ota_version(), "no_ping");
        nvs_put("try_ver", "");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_ota_mark_app_invalid_rollback_and_reboot();
        pending = false;   // alleen als terugkeren niet kon
    }

    if (!capable || pending || busy || paused || !offer.present) {
        return;
    }
    if (strcmp(offer.version, ota_version()) == 0) {
        return;
    }
    if (offer.variant[0] != '\0' && strcmp(offer.variant, kVariant) != 0) {
        return;
    }
    if (failures_for(offer.version) >= kMaxTries) {
        return;
    }
    if (last_fail != 0 && esp_timer_get_time() - last_fail < kRetryUs) {
        return;
    }
    if (mac == nullptr || mac[0] == '\0' || key == nullptr || key[0] == '\0' || !in_window()) {
        return;
    }
    const esp_partition_t *part = other_slot();
    if (part == nullptr) {
        return;
    }

    ESP_LOGI(TAG, "update %s -> %s naar %s (%u B)", ota_version(), offer.version, part->label,
             static_cast<unsigned>(offer.size));
    busy = true;
    ota_camera_hold = true;                      // cameratask pauzeert
    vTaskDelay(pdMS_TO_TICKS(kHoldWaitUs / 1000));
    Offer o = offer;
    const char *err = download_and_verify(o, part, mac, key);
    busy = false;

    if (err == nullptr && esp_ota_set_boot_partition(part) != ESP_OK) {
        err = "set_boot";
    }
    if (err != nullptr) {
        ota_camera_hold = false;
        last_fail = esp_timer_get_time();
        count_failure(o.version);
        set_result("failed:%s:%s", o.version, err);
        return;
    }
    nvs_put("try_ver", o.version);
    ESP_LOGI(TAG, "klaar, herstart naar %s", o.version);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}
