#include "ble_setup.h"
#include "human_face_detect.hpp"
#include "pedestrian_detect.hpp"
#include "human_face_recognition.hpp"
#include "ota.h"

#include "driver/gpio.h"
#include "driver/temperature_sensor.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_jpeg_dec.h"
#include "img_converters.h"
#include "esp_crt_bundle.h"
#include "esp_random.h"
#include "esp_sntp.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <strings.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <cstring>

namespace {

constexpr char TAG[] = "camera";
constexpr int kMaxPhotos = 50;
constexpr int kBurstPhotos = 2;
constexpr int kBurstGapMs = 300;
constexpr int64_t kCooldownUs = 15 * 1000 * 1000;
// Blijft iemand in beeld (bv. in de keuken): geen nieuwe reeks tot het beeld
// zo lang leeg is, en zolang iemand blijft hoogstens één reeks per kStayRepeatUs.
constexpr int64_t kEmptyUs = 10LL * 1000 * 1000;
constexpr int64_t kStayRepeatUs = 5LL * 60 * 1000 * 1000;
volatile int64_t box_presence_at = 0;   // laatste keer dat er een mens in beeld was (ook stilstaand)
constexpr float kFaceMin = 0.50f;
constexpr float kPersonMin = 0.70f;     // echte mensen gaven 0,72-0,91; handen en lampen lager

bool camera_up = false;

// Temperatuur van de chip (graden C), om de warmte in de doos te volgen.
float chip_temperature() {
    static temperature_sensor_handle_t tsens = nullptr;
    if (tsens == nullptr) {
        temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(10, 80);
        if (temperature_sensor_install(&cfg, &tsens) != ESP_OK || temperature_sensor_enable(tsens) != ESP_OK) {
            tsens = nullptr;
            return -100.f;
        }
    }
    float celsius = -100.f;
    temperature_sensor_get_celsius(tsens, &celsius);
    return celsius;
}

// Doos: in de grote stand kijken (foto = het beeld waarop de mens gezien werd).
#ifndef BOX_BIG_WATCH
#define BOX_BIG_WATCH 1
#endif
constexpr bool kBoxBigWatch = BOX_BIG_WATCH;

// Te warm in de doos? Dan trager kijken tot de chip afkoelt.
constexpr float kHotC = 70.f;
constexpr float kCoolC = 63.f;
constexpr int kHotPauseMs = 400;
volatile int box_looks_per_min = 0;   // hoeveel beelden per minuut nagekeken (voor het logboek)
volatile bool box_slow = false;
char camera_mode = 0;   // 'd' = klein beeld (RGB565), 'b' = doos: groot JPEG-beeld
bool sd_ready = false;
HumanFaceDetect *faces = nullptr;
HumanFaceFeat *face_feat = nullptr;   // gezicht -> kenmerken, om dezelfde persoon te herkennen
PedestrianDetect *people = nullptr;    // mensen herkennen (~0,1 s per beeld)
volatile bool snap_requested = false;
volatile bool look_requested = false;
volatile bool armed = false;
volatile char wifi_job = 0;
volatile bool wifi_job_busy = false;
volatile bool wifi_armed = false;
char device_mac[13] = {};
// Wachter: de cameratask zet dit elke ronde. Blijft het stil, dan herstart de camera.
volatile int64_t run_beat = 0;

camera_config_t base_config() {
    camera_config_t config = {};
    config.pin_pwdn = -1;
    config.pin_reset = -1;
    config.pin_xclk = 10;
    config.pin_sccb_sda = 40;
    config.pin_sccb_scl = 39;
    config.pin_d7 = 48;
    config.pin_d6 = 11;
    config.pin_d5 = 12;
    config.pin_d4 = 14;
    config.pin_d3 = 16;
    config.pin_d2 = 18;
    config.pin_d1 = 17;
    config.pin_d0 = 15;
    config.pin_vsync = 38;
    config.pin_href = 47;
    config.pin_pclk = 13;
    config.xclk_freq_hz = 20000000;
    config.ledc_timer = LEDC_TIMER_0;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.jpeg_quality = 6;    // lager = scherper; 6 bij 1024x768 is goed genoeg (dominique)
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.sccb_i2c_port = 0;
    return config;
}

// Zou de doos met de lens op zijn kop liggen: dan draait de sensor elk beeld 180 graden
// (verticaal én horizontaal spiegelen), zodat foto's en herkenning rechtop zijn.
constexpr bool kSensorUpsideDown = false;
// Zoals de doos nu ligt, kwam het beeld links-rechts gespiegeld binnen (dominique, 2026-12-01).
constexpr bool kSensorMirrored = true;
constexpr int kPhotoDenoise = 5;     // 0 = uit, 1-8 = steeds sterker
constexpr int kPhotoSharpness = 1;   // -3 tot 3

bool start_camera(pixformat_t format, framesize_t size) {
    static bool pins_ready = false;
    if (!pins_ready) {
        gpio_reset_pin(GPIO_NUM_39);
        gpio_reset_pin(GPIO_NUM_40);
        pins_ready = true;
    }
    if (camera_up) {
        esp_camera_deinit();
        camera_up = false;
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    camera_config_t config = base_config();
    config.pixel_format = format;
    config.frame_size = size;
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera start mislukt (%s)", esp_err_to_name(err));
        return false;
    }
    camera_up = true;
    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor != nullptr) {
        ESP_LOGI(TAG, "Sensor pid 0x%04x", sensor->id.PID);
        // Standaardstand van de sensor één keer onthouden, dan omdraaien waar nodig.
        static int base_vflip = -1;
        static int base_hmirror = -1;
        if (base_vflip < 0) {
            base_vflip = sensor->status.vflip;
            base_hmirror = sensor->status.hmirror;
        }
        const bool flip_v = kSensorUpsideDown;
        const bool flip_h = kSensorUpsideDown != kSensorMirrored;
        sensor->set_vflip(sensor, flip_v ? !base_vflip : base_vflip);
        sensor->set_hmirror(sensor, flip_h ? !base_hmirror : base_hmirror);
        // Foto (JPEG): minder korrel. Ruisonderdrukking van de sensor, dode en witte
        // pixels wegwerken, en iets scherper. Voor de herkenning (RGB565) niet nodig.
        if (format == PIXFORMAT_JPEG) {
            ESP_LOGI(TAG, "sensor voor: denoise %d, scherpte %d, gain-plafond %d, bpc %d, wpc %d",
                     sensor->status.denoise, sensor->status.sharpness, sensor->status.gainceiling,
                     sensor->status.bpc, sensor->status.wpc);
            sensor->set_denoise(sensor, kPhotoDenoise);
            sensor->set_sharpness(sensor, kPhotoSharpness);
            sensor->set_bpc(sensor, 1);
            sensor->set_wpc(sensor, 1);
        }
    }
    return true;
}

// Camera in de doos: altijd in de grote stand kijken (1024x768 JPEG). De foto is
// dan precies het beeld waarop de mens gezien werd; geen omschakeltijd meer.
bool start_box_watch() {
    const framesize_t sizes[] = {FRAMESIZE_XGA, FRAMESIZE_SVGA};
    for (framesize_t size : sizes) {
        if (start_camera(PIXFORMAT_JPEG, size)) {
            camera_mode = 'b';
            return true;
        }
    }
    return false;
}

bool start_detect() {
    camera_mode = 'd';
    const framesize_t sizes[] = {FRAMESIZE_QVGA, FRAMESIZE_QQVGA, FRAMESIZE_HQVGA};
    // Na een fotoreeks kan het interne geheugen even versnipperd zijn: een paar
    // keer opnieuw proberen in plaats van de camera definitief te laten stoppen.
    for (int attempt = 0; attempt < 5; attempt++) {
        for (framesize_t size : sizes) {
            if (start_camera(PIXFORMAT_RGB565, size)) {
                return true;
            }
        }
        ESP_LOGW(TAG, "Lage resolutie lukt niet (poging %d), intern vrij %u, grootste blok %u", attempt + 1,
                 static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA)));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGE(TAG, "Lage resolutie lukt niet");
    return false;
}

bool spi_ready = false;
sdmmc_card_t *sd_card = nullptr;   // voor de kaartsnelheid tijdens het schrijven

bool mount_sd() {
    if (sd_ready) {
        return true;
    }

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {};
    mount_config.format_if_mount_failed = false;
    mount_config.max_files = 5;
    mount_config.allocation_unit_size = 16 * 1024;

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.max_freq_khz = 400;

    if (!spi_ready) {
        vTaskDelay(pdMS_TO_TICKS(300));
        spi_bus_config_t bus_cfg = {};
        bus_cfg.mosi_io_num = 9;
        bus_cfg.miso_io_num = 8;
        bus_cfg.sclk_io_num = 7;
        bus_cfg.quadwp_io_num = -1;
        bus_cfg.quadhd_io_num = -1;
        bus_cfg.max_transfer_sz = 16384;

        esp_err_t bus = spi_bus_initialize(static_cast<spi_host_device_t>(host.slot), &bus_cfg, SDSPI_DEFAULT_DMA);
        if (bus != ESP_OK && bus != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "SPI voor de kaart mislukt (%s)", esp_err_to_name(bus));
            return false;
        }
        spi_ready = true;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = GPIO_NUM_21;
    slot_config.host_id = static_cast<spi_host_device_t>(host.slot);

    const int speeds[] = {400, 1000, 4000, 10000};
    sdmmc_card_t *card = nullptr;
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < 8; attempt++) {
        if (attempt > 0) {
            vTaskDelay(pdMS_TO_TICKS(300));
        }
        host.max_freq_khz = speeds[attempt % 4];
        err = esp_vfs_fat_sdspi_mount("/sdcard", &host, &slot_config, &mount_config, &card);
        if (err == ESP_OK) {
            break;
        }
        ESP_LOGW(TAG, "Kaart poging %d mislukt (%s)", attempt + 1, esp_err_to_name(err));
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SD-kaart niet leesbaar (%s). FAT32, tot 32 GB.", esp_err_to_name(err));
        return false;
    }

    uint64_t bytes = static_cast<uint64_t>(card->csd.capacity) * card->csd.sector_size;
    // Opstarten lukt het best traag; daarna mag de kaart sneller (schrijven was ~40 KB/s).
    sd_card = card;
    if (host.max_freq_khz < 10000 && sdspi_host_set_card_clk(card->host.slot, 10000) == ESP_OK) {
        card->max_freq_khz = 10000;
    }
    ESP_LOGI(TAG, "Kaart klaar, %u MB, %d kHz", static_cast<unsigned>(bytes / (1024 * 1024)), card->max_freq_khz);
    int photos = 0;
    DIR *dir = opendir("/sdcard");
    if (dir != nullptr) {
        while (dirent *ent = readdir(dir)) {
            const char *name = ent->d_name;
            size_t n = strlen(name);
            if (n == 9 && name[0] == 'p' && name[5] == '.' && strcmp(name + 6, "jpg") == 0) {
                bool digits = true;
                for (int i = 1; i <= 4; i++) {
                    if (name[i] < '0' || name[i] > '9') {
                        digits = false;
                    }
                }
                if (digits) {
                    photos++;
                    ESP_LOGI(TAG, "Kaart bestand %s", name);
                }
            }
        }
        closedir(dir);
    }
    ESP_LOGI(TAG, "Kaart beelden %d", photos);
    sd_ready = true;
    return true;
}

int next_photo_index() {
    for (int i = 1; i <= kMaxPhotos; i++) {
        char path[32];
        snprintf(path, sizeof(path), "/sdcard/p%04d.jpg", i);
        FILE *file = fopen(path, "rb");
        if (file == nullptr) {
            return i;
        }
        fclose(file);
    }
    return -1;
}

void append_log(const char *path, size_t bytes) {
    FILE *file = fopen("/sdcard/log.txt", "a");
    if (file == nullptr) {
        return;
    }
    long long ms = esp_timer_get_time() / 1000;
    fprintf(file, "t=%lld ms file=%s bytes=%u\n", ms, path, static_cast<unsigned>(bytes));
    fclose(file);
}

// ---------- foto's van de camera in de doos ----------
// Elke foto wordt meteen versleuteld met de sleutel van WinProx en via wifi
// verstuurd. De SD-kaart bleek naast de camera niet betrouwbaar. Zonder wifi
// wachten de foto's in PSRAM (hooguit kBoxQueue; de oudste gaan eerst weg).
// Naam = opnametijd in hex (+ "-n" binnen dezelfde seconde).

volatile bool box_ready = false;      // ingeschreven + fotosleutel
// Schermuren uit WinProx (minuten na middernacht, lokale tijd); -1 = altijd.
volatile int box_on_from = -1;
volatile int box_on_until = -1;

// Binnen de schermuren? Zonder juiste tijd of zonder uren: altijd ja.
bool box_in_hours() {
    if (box_on_from < 0 || box_on_until < 0 || box_on_from == box_on_until) {
        return true;
    }
    time_t now = time(nullptr);
    if (now < 1700000000) {
        return true;
    }
    struct tm local;
    localtime_r(&now, &local);
    int m = local.tm_hour * 60 + local.tm_min;
    return box_on_from < box_on_until ? (m >= box_on_from && m < box_on_until)
                                      : (m >= box_on_from || m < box_on_until);
}

int parse_hhmm(const char *text) {
    int h = 0;
    int m = 0;
    if (text == nullptr || sscanf(text, "%d:%d", &h, &m) != 2 || h < 0 || h > 23 || m < 0 || m > 59) {
        return -1;
    }
    return h * 60 + m;
}
SemaphoreHandle_t sd_lock = nullptr;  // camera herstarten en uploaden niet tegelijk

constexpr int kBoxQueue = 30;   // ~60 KB per foto: hooguit ~2 MB PSRAM als het net wegvalt
struct BoxUpload {
    uint8_t *data;
    size_t len;
    char name[20];
};
BoxUpload box_queue[kBoxQueue] = {};
int box_queue_count = 0;
SemaphoreHandle_t box_queue_lock = nullptr;

void sd_take() {
    if (sd_lock != nullptr) {
        xSemaphoreTake(sd_lock, portMAX_DELAY);
    }
}

void sd_give() {
    if (sd_lock != nullptr) {
        xSemaphoreGive(sd_lock);
    }
}

bool save_box_photo(const uint8_t *jpeg, size_t len) {
    size_t sealed_len = 0;
    uint8_t *sealed = cam_seal_photo(jpeg, len, &sealed_len);
    if (sealed == nullptr) {
        ESP_LOGE(TAG, "Versleutelen mislukt");
        return false;
    }
    static time_t last_second = 0;
    static int same_second = 0;
    time_t now = time(nullptr);
    same_second = (now == last_second) ? same_second + 1 : 0;
    last_second = now;
    BoxUpload item = {sealed, sealed_len, {}};
    if (same_second == 0) {
        snprintf(item.name, sizeof(item.name), "%08lX.WPX", static_cast<unsigned long>(now));
    } else {
        snprintf(item.name, sizeof(item.name), "%08lX-%d.WPX", static_cast<unsigned long>(now), same_second);
    }
    xSemaphoreTake(box_queue_lock, portMAX_DELAY);
    if (box_queue_count == kBoxQueue) {
        free(box_queue[0].data);        // vol: de oudste valt weg
        memmove(box_queue, box_queue + 1, sizeof(BoxUpload) * (kBoxQueue - 1));
        box_queue_count--;
    }
    box_queue[box_queue_count++] = item;
    xSemaphoreGive(box_queue_lock);
    ESP_LOGI(TAG, "Versleutelde foto %s (%u bytes) klaar om te versturen", item.name, static_cast<unsigned>(sealed_len));
    return true;
}

// Foto's van één reeks, bewaard tot de camera stilstaat.
constexpr int kBoxPending = 3;
uint8_t *box_pending[kBoxPending] = {};
size_t box_pending_len[kBoxPending] = {};
int box_pending_w[kBoxPending] = {};
int box_pending_h[kBoxPending] = {};
int box_pending_count = 0;

bool box_keep(const uint8_t *jpeg, size_t len, int width, int height) {
    if (box_pending_count >= kBoxPending) {
        return false;
    }
    uint8_t *copy = static_cast<uint8_t *>(heap_caps_malloc(len, MALLOC_CAP_SPIRAM));
    if (copy == nullptr) {
        return false;
    }
    memcpy(copy, jpeg, len);
    ESP_LOGI(TAG, "foto %dx%d, %u bytes, einde %02X%02X", width, height, static_cast<unsigned>(len),
             len > 2 ? jpeg[len - 2] : 0, len > 2 ? jpeg[len - 1] : 0);
    box_pending[box_pending_count] = copy;
    box_pending_len[box_pending_count] = len;
    box_pending_w[box_pending_count] = width;
    box_pending_h[box_pending_count] = height;
    box_pending_count++;
    return true;
}

bool photo_has_person(const uint8_t *jpeg, size_t len, int width, int height);

// Camera uit, dan de reeks versleuteld wegschrijven.
bool box_first_checked = false;   // foto 0 is het beeld waarop de mens al gezien werd

bool box_flush() {
    if (box_pending_count == 0) {
        return false;
    }
    int saved = 0;
    int empty = 0;
    for (int i = 0; i < box_pending_count; i++) {
        // Enkel foto's waarop echt een mens staat; wie al weg is, levert geen lege foto.
        bool ok = (i == 0 && box_first_checked)
            || photo_has_person(box_pending[i], box_pending_len[i], box_pending_w[i], box_pending_h[i]);
        if (!ok) {
            empty++;
        } else if (save_box_photo(box_pending[i], box_pending_len[i])) {
            saved++;
        }
        free(box_pending[i]);
        box_pending[i] = nullptr;
    }
    box_pending_count = 0;
    box_first_checked = false;
    ESP_LOGI(TAG, "Reeks: %d bewaard, %d zonder mens; intern vrij %u, grootste DMA-blok %u", saved, empty,
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
             static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA)));
    return saved > 0;
}

// Eén versleutelde foto naar WinProx. 0 = ok, -1 = fout (later opnieuw).
int upload_box_photo(const BoxUpload &item, const char *key) {
    static const char kBoundary[] = "----wpxbox7d3f";
    char head[256];
    int head_len = snprintf(head, sizeof(head),
                            "--%s\r\nContent-Disposition: form-data; name=\"name\"\r\n\r\n%s\r\n"
                            "--%s\r\nContent-Disposition: form-data; name=\"photo\"; filename=\"%s\"\r\n"
                            "Content-Type: application/octet-stream\r\n\r\n",
                            kBoundary, item.name, kBoundary, item.name);
    char tail[40];
    int tail_len = snprintf(tail, sizeof(tail), "\r\n--%s--\r\n", kBoundary);
    size_t total = head_len + item.len + tail_len;
    uint8_t *body = static_cast<uint8_t *>(heap_caps_malloc(total, MALLOC_CAP_SPIRAM));
    if (body == nullptr) {
        return -1;
    }
    memcpy(body, head, head_len);
    memcpy(body + head_len, item.data, item.len);
    memcpy(body + head_len + item.len, tail, tail_len);

    esp_http_client_config_t config = {};
    config.url = "https://winprox.app/api/v1/cameras/box-photos";
    config.method = HTTP_METHOD_POST;
    config.timeout_ms = 20000;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        free(body);
        return -1;
    }
    char ctype[64];
    snprintf(ctype, sizeof(ctype), "multipart/form-data; boundary=%s", kBoundary);
    esp_http_client_set_header(client, "Content-Type", ctype);
    esp_http_client_set_header(client, "Accept", "application/json");
    esp_http_client_set_header(client, "X-WinProx-Camera-Key", key);
    esp_http_client_set_post_field(client, reinterpret_cast<const char *>(body), static_cast<int>(total));
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    free(body);
    // 409/422: de server wil deze foto nooit; niet blijven proberen.
    if (err == ESP_OK && (status == 200 || status == 201 || status == 409 || status == 422)) {
        return 0;
    }
    return -1;
}

// Wachtrij versturen (vanuit de kaarttaak). Stopt bij de eerste fout.
void upload_box_queue(const char *key) {
    int sent = 0;
    while (true) {
        xSemaphoreTake(box_queue_lock, portMAX_DELAY);
        if (box_queue_count == 0) {
            xSemaphoreGive(box_queue_lock);
            break;
        }
        BoxUpload item = box_queue[0];
        xSemaphoreGive(box_queue_lock);

        sd_take();                       // niet tijdens het herstarten van de camera
        int r = upload_box_photo(item, key);
        sd_give();
        if (r != 0) {
            ESP_LOGW(TAG, "Versturen %s mislukt, later opnieuw", item.name);
            break;
        }
        xSemaphoreTake(box_queue_lock, portMAX_DELAY);
        if (box_queue_count > 0 && box_queue[0].data == item.data) {
            free(box_queue[0].data);
            memmove(box_queue, box_queue + 1, sizeof(BoxUpload) * (kBoxQueue - 1));
            box_queue_count--;
        }
        xSemaphoreGive(box_queue_lock);
        sent++;
    }
    if (sent > 0) {
        ESP_LOGI(TAG, "Foto's naar WinProx: %d verstuurd", sent);
    }
}

// Plat, USB-kabel naar links: het hoofd staat rechts. 90° tegen de klok zet het bovenaan.
// 90 graden met de klok mee (RGB565). Breedte en hoogte wisselen.
void rotate90_cw(const uint8_t *src, int width, int height, uint8_t *dst) {
    for (int y = 0; y < height; y++) {
        for (int x = 0; x < width; x++) {
            const int src_i = (y * width + x) * 2;
            const int dst_x = height - 1 - y;
            const int dst_y = x;
            const int dst_i = (dst_y * height + dst_x) * 2;
            dst[dst_i] = src[src_i];
            dst[dst_i + 1] = src[src_i + 1];
        }
    }
}

bool rotate90_ccw(const uint8_t *src, int width, int height, uint8_t *dst) {
    if (src == nullptr || dst == nullptr || width < 2 || height < 2) {
        return false;
    }
    for (int y = 0; y < height; y++) {
        for (int x = 0; x < width; x++) {
            const int src_i = (y * width + x) * 2;
            const int dst_x = y;
            const int dst_y = width - 1 - x;
            const int dst_i = (dst_y * height + dst_x) * 2;
            dst[dst_i] = src[src_i];
            dst[dst_i + 1] = src[src_i + 1];
        }
    }
    return true;
}

void write_base64(const uint8_t *data, size_t len) {
    static const char table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    char line[65];
    int col = 0;
    size_t i = 0;
    while (i < len) {
        size_t left = len - i;
        uint32_t b0 = data[i];
        uint32_t b1 = left > 1 ? data[i + 1] : 0;
        uint32_t b2 = left > 2 ? data[i + 2] : 0;
        uint32_t n = (b0 << 16) | (b1 << 8) | b2;
        line[col++] = table[(n >> 18) & 63];
        line[col++] = table[(n >> 12) & 63];
        line[col++] = left > 1 ? table[(n >> 6) & 63] : '=';
        line[col++] = left > 2 ? table[n & 63] : '=';
        if (left < 3) {
            break;
        }
        i += 3;
        if (col >= 64) {
            line[col] = '\0';
            printf("%s\n", line);
            col = 0;
        }
    }
    if (col > 0) {
        line[col] = '\0';
        printf("%s\n", line);
    }
    fflush(stdout);
}

bool upload_named(const char *name, const uint8_t *data, size_t len);
void wifi_report_fail();
bool wifi_report_saved(const char *name);

bool deliver_jpeg(camera_fb_t *kept, bool send_over_usb, const char *upload_name = nullptr) {
    if (kept == nullptr || kept->len <= 100 || kept->buf[0] != 0xFF || kept->buf[1] != 0xD8) {
        ESP_LOGE(TAG, "Geen geldige JPEG");
        return false;
    }

    // Het ruwe JPEG gaat meteen naar de kaart. Draaien gebeurt in de site:
    // een volledige hercodering blokkeert hier de melding dat het bestand er staat.
    const uint8_t *bytes = kept->buf;
    size_t nbytes = kept->len;

    // Camera in de doos: nooit leesbaar op de kaart, alleen versleuteld.
    // Camera in de doos: eerst een kopie in PSRAM. Schrijven pas als de camera
    // stilstaat; kaart en beeldstroom samen lieten de kaart time-outen.
    if (upload_name == nullptr && !send_over_usb && box_ready) {
        return box_keep(bytes, nbytes, kept->width, kept->height);
    }

    if (upload_name != nullptr) {
        bool uploaded = upload_named(upload_name, bytes, nbytes);
        if (sd_ready && !box_ready) {
            int index = next_photo_index();
            if (index > 0) {
                char path[32];
                snprintf(path, sizeof(path), "/sdcard/p%04d.jpg", index);
                FILE *file = fopen(path, "wb");
                if (file != nullptr) {
                    size_t written = fwrite(bytes, 1, nbytes, file);
                    fclose(file);
                    if (written == nbytes) {
                        append_log(path, written);
                    }
                }
            }
        }
        return uploaded;
    }

    bool saved = false;
    if (send_over_usb) {
        printf("PHOTO_BEGIN %u\n", static_cast<unsigned>(nbytes));
        fflush(stdout);
        write_base64(bytes, nbytes);
        printf("PHOTO_END\n");
        fflush(stdout);
        saved = true;
    }

    int index = sd_ready ? next_photo_index() : -1;
    if (index < 0) {
        if (sd_ready) {
            ESP_LOGW(TAG, "50 fotos, ik sla niet meer op");
        }
        return saved;
    }

    char path[32];
    snprintf(path, sizeof(path), "/sdcard/p%04d.jpg", index);
    FILE *file = fopen(path, "wb");
    if (file == nullptr) {
        ESP_LOGE(TAG, "Kan %s niet openen", path);
        return saved;
    }
    size_t written = fwrite(bytes, 1, nbytes, file);
    fclose(file);
    if (written != nbytes) {
        ESP_LOGE(TAG, "Schrijven van %s mislukt", path);
        return saved;
    }
    ESP_LOGI(TAG, "Foto %s (%u bytes)", path, static_cast<unsigned>(written));
    append_log(path, written);
    return true;
}

bool take_photo(bool send_over_usb, int count, const char * const *upload_names = nullptr) {
    if (count < 1) {
        count = 1;
    }
    if (upload_names == nullptr && !send_over_usb && !box_ready && (!sd_ready || next_photo_index() < 0)) {
        if (sd_ready) {
            ESP_LOGW(TAG, "50 fotos, ik sla niet meer op");
        }
        return false;
    }

    // In de doos: 1024x768. 1600x1200 werkt ook, maar ~300 KB per foto is te veel opslag.
    const framesize_t box_sizes[] = {FRAMESIZE_XGA, FRAMESIZE_SVGA, FRAMESIZE_SXGA, FRAMESIZE_UXGA};
    const framesize_t test_sizes[] = {FRAMESIZE_XGA, FRAMESIZE_SVGA, FRAMESIZE_SXGA, FRAMESIZE_UXGA};
    const framesize_t *sizes = box_ready ? box_sizes : test_sizes;
    framesize_t used = FRAMESIZE_INVALID;
    for (int i = 0; i < 4; i++) {
        framesize_t size = sizes[i];
        if (start_camera(PIXFORMAT_JPEG, size)) {
            used = size;
            break;
        }
    }
    if (used == FRAMESIZE_INVALID) {
        return false;
    }

    int got = 0;
    int delivered = 0;
    int misses = 0;
    bool any = false;
    const int64_t deadline = esp_timer_get_time() + 8 * 1000 * 1000;
    while (delivered < count && misses < 40 && esp_timer_get_time() < deadline) {
        camera_fb_t *frame = esp_camera_fb_get();
        if (frame == nullptr) {
            misses++;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        misses = 0;
        got++;
        // Opwarmbeelden voor belichting; in de doos volstaan er minder (sneller terug).
        if (got < (box_ready ? 4 : 8)) {
            esp_camera_fb_return(frame);
            vTaskDelay(pdMS_TO_TICKS(60));
            continue;
        }
        const char *upload_name = upload_names != nullptr ? upload_names[delivered] : nullptr;
        const bool stored = deliver_jpeg(frame, send_over_usb, upload_name);
        esp_camera_fb_return(frame);
        if (!stored) {
            misses++;
            continue;
        }
        any = true;
        delivered++;
        if (delivered < count) {
            vTaskDelay(pdMS_TO_TICKS(kBurstGapMs));
        }
    }
    return any;
}

struct FaceHit {
    int count;
    float best;
};

// Een "persoon" die het hele beeld vult (alle vier randen) is ruis van het model:
// lampen, plafond of iets vlak voor de lens. Een echte mens staat erin, niet errond.
template <typename R>
bool real_person(const R &found, int width, int height) {
    if (found.box.size() < 4) {
        return false;
    }
    const int m = 4;
    const bool all_edges = found.box[0] <= m && found.box[1] <= m && found.box[2] >= width - 1 - m
                           && found.box[3] >= height - 1 - m;
    return !all_edges;
}

// Iets dat lang op dezelfde plek als "persoon" gezien wordt (kast, lamp, jas aan
// de muur), is geen voorbijganger. Elke doos wordt onthouden; wie al vaak op
// dezelfde plek stond, telt niet meer. Een echte mens is al gefotografeerd voor
// hij zo lang stilstaat.
struct StaticBox {
    int box[4];
    int hits;
    int64_t first;   // eerste keer op deze plek gezien
    int64_t last;
};
constexpr int kStaticSlots = 8;
constexpr int kStaticHits = 6;                       // ~2 s op dezelfde plek
constexpr int64_t kStaticForget = 120LL * 1000000LL;  // 2 min niet meer gezien: vergeten
// Al 2 minuten op dezelfde plek "persoon" = een ding (deur, kast, schaduw), geen mens.
// In een donker beeld verspringt zo'n doos een beetje door de ruis; elke doos die er
// half op ligt, telt dan ook niet. Zonder dit hield een deur het beeld "bezet" en kwam
// er om de 5 minuten (kStayRepeatUs) een reeks lege foto's (De Duinhuisjes, dec 2026).
constexpr int64_t kThingUs = 120LL * 1000000LL;
constexpr float kThingOverlap = 0.5f;
StaticBox static_boxes[kStaticSlots] = {};

float box_overlap(const int *a, const int *b) {
    const int x1 = a[0] > b[0] ? a[0] : b[0];
    const int y1 = a[1] > b[1] ? a[1] : b[1];
    const int x2 = a[2] < b[2] ? a[2] : b[2];
    const int y2 = a[3] < b[3] ? a[3] : b[3];
    if (x2 <= x1 || y2 <= y1) {
        return 0.f;
    }
    const float inter = static_cast<float>(x2 - x1) * (y2 - y1);
    const float area_a = static_cast<float>(a[2] - a[0]) * (a[3] - a[1]);
    const float area_b = static_cast<float>(b[2] - b[0]) * (b[3] - b[1]);
    return inter / (area_a + area_b - inter);
}

// Onthoudt de doos en zegt of ze al lang op dezelfde plek staat.
template <typename R>
bool static_person(const R &found) {
    const int box[4] = {found.box[0], found.box[1], found.box[2], found.box[3]};
    const int64_t now = esp_timer_get_time();
    int oldest = 0;
    for (int i = 0; i < kStaticSlots; i++) {
        StaticBox &slot = static_boxes[i];
        if (slot.hits > 0 && now - slot.last > kStaticForget) {
            slot.hits = 0;
        }
        if (slot.hits > 0 && box_overlap(slot.box, box) >= 0.8f) {
            const bool was_static = slot.hits >= kStaticHits;
            slot.hits++;
            slot.last = now;
            return was_static;
        }
        // Vrije plek of de langst niet geziene doos wordt vervangen.
        const StaticBox &best = static_boxes[oldest];
        if (best.hits != 0 && (slot.hits == 0 || slot.last < best.last)) {
            oldest = i;
        }
    }
    StaticBox &slot = static_boxes[oldest];
    memcpy(slot.box, box, sizeof(box));
    slot.hits = 1;
    slot.first = now;
    slot.last = now;
    return false;
}

// Ligt deze doos (in kWatchW x kWatchH) op een ding dat al lang als "persoon" gezien wordt?
bool on_thing(const int *box) {
    const int64_t now = esp_timer_get_time();
    for (int i = 0; i < kStaticSlots; i++) {
        const StaticBox &slot = static_boxes[i];
        if (slot.hits >= kStaticHits && now - slot.last <= kStaticForget && slot.last - slot.first >= kThingUs
            && box_overlap(slot.box, box) >= kThingOverlap) {
            return true;
        }
    }
    return false;
}

// Zelfde, voor een doos uit een beeld van width x height (bv. de controle van foto 2).
template <typename R>
bool on_thing_scaled(const R &found, int width, int height);

// Ligt de sensor op zijn zij in de doos? Dan draaien we elk beeld een kwartslag,
// want het model kent mensen rechtop. Sinds 2026-11-30 staat de doos liggend: niet draaien.
constexpr bool kSensorSideways = false;

// Personenmodel (~0,1 s per beeld): snel genoeg voor wie voorbijloopt.
FaceHit look_for_people(const camera_fb_t *frame) {
    static uint8_t *upright = nullptr;
    static size_t upright_cap = 0;
    const size_t need = static_cast<size_t>(frame->width) * frame->height * 2;
    if (kSensorSideways && upright_cap < need) {
        free(upright);
        upright = static_cast<uint8_t *>(heap_caps_malloc(need, MALLOC_CAP_SPIRAM));
        upright_cap = upright != nullptr ? need : 0;
    }
    dl::image::img_t image = {};
    if (kSensorSideways && upright != nullptr) {
        rotate90_cw(frame->buf, frame->width, frame->height, upright);
        image.data = upright;
        image.width = static_cast<uint16_t>(frame->height);
        image.height = static_cast<uint16_t>(frame->width);
    } else {
        image.data = frame->buf;
        image.width = static_cast<uint16_t>(frame->width);
        image.height = static_cast<uint16_t>(frame->height);
    }
    image.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565BE;

    FaceHit hit = {0, 0.f};
    for (const auto &person : people->run(image)) {
        if (!real_person(person, image.width, image.height)) {
            continue;
        }
        if (static_person(person)) {
            ESP_LOGI(TAG, "vast %.2f %d,%d %d,%d", person.score, person.box[0], person.box[1], person.box[2], person.box[3]);
            continue;
        }
        hit.count++;
        if (person.score > hit.best) {
            hit.best = person.score;
        }
        ESP_LOGI(TAG, "doos %.2f %d,%d %d,%d", person.score, person.box[0], person.box[1], person.box[2], person.box[3]);
    }
    return hit;
}

constexpr float kPhotoPersonMin = 0.60f;

bool photo_has_person(const uint8_t *jpeg, size_t len, int width, int height) {
    if (people == nullptr || width <= 0 || height <= 0) {
        return false;
    }
    // Kleine foto (herkenningsbeeld 320x240) niet verkleinen, grote op 1/4.
    const bool small = width <= 640;
    int w = small ? width : width / 4;
    int h = small ? height : height / 4;
    uint8_t *rgb = static_cast<uint8_t *>(heap_caps_malloc(static_cast<size_t>(w) * h * 2, MALLOC_CAP_SPIRAM));
    if (rgb == nullptr) {
        return false;
    }
    bool person = false;
    uint8_t *up = static_cast<uint8_t *>(heap_caps_malloc(static_cast<size_t>(w) * h * 2, MALLOC_CAP_SPIRAM));
    if (up != nullptr && jpg2rgb565_bounded(jpeg, len, rgb, static_cast<size_t>(w) * h * 2, small ? JPG_SCALE_NONE : JPG_SCALE_4X)) {
        dl::image::img_t image = {};
        if (kSensorSideways) {
            rotate90_cw(rgb, w, h, up);
            image.data = up;
            image.width = static_cast<uint16_t>(h);
            image.height = static_cast<uint16_t>(w);
        } else {
            image.data = rgb;
            image.width = static_cast<uint16_t>(w);
            image.height = static_cast<uint16_t>(h);
        }
        vTaskDelay(1);
        // De bytevolgorde van de JPEG-decoder is niet zeker: eerst LE, anders BE.
        float best_le = 0.f;
        float best_be = 0.f;
        image.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE;
        for (const auto &found : people->run(image)) {
            if (real_person(found, image.width, image.height) && !on_thing_scaled(found, image.width, image.height)
                && found.score > best_le) {
                best_le = found.score;
            }
        }
        if (best_le < kPhotoPersonMin) {
            vTaskDelay(1);
            image.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565BE;
            for (const auto &found : people->run(image)) {
                if (real_person(found, image.width, image.height) && !on_thing_scaled(found, image.width, image.height)
                    && found.score > best_be) {
                    best_be = found.score;
                }
            }
        }
        person = best_le >= kPhotoPersonMin || best_be >= kPhotoPersonMin;
        ESP_LOGI(TAG, "controle foto: persoon LE %.2f BE %.2f", best_le, best_be);
    } else {
        ESP_LOGW(TAG, "controle foto: JPEG %dx%d niet te lezen", width, height);
    }
    free(up);
    free(rgb);
    vTaskDelay(pdMS_TO_TICKS(20));
    return person;
}

// Grote JPEG (1024x768) verkleind naar 320x240 voor het personenmodel, met de snelle
// JPEG-decoder van Espressif (de oude deed er ~530 ms over, te traag voor voorbijgangers).
constexpr int kWatchW = 320;
constexpr int kWatchH = 240;

bool decode_small(const uint8_t *jpeg, size_t len, uint8_t *out) {
    static jpeg_dec_handle_t dec = nullptr;
    if (dec == nullptr) {
        jpeg_dec_config_t cfg = DEFAULT_JPEG_DEC_CONFIG();
        cfg.output_type = JPEG_PIXEL_FORMAT_RGB565_LE;
        cfg.scale.width = kWatchW;
        cfg.scale.height = kWatchH;
        if (jpeg_dec_open(&cfg, &dec) != JPEG_ERR_OK) {
            dec = nullptr;
            return false;
        }
    }
    jpeg_dec_io_t io = {};
    io.inbuf = const_cast<uint8_t *>(jpeg);
    io.inbuf_len = static_cast<int>(len);
    jpeg_dec_header_info_t info = {};
    if (jpeg_dec_parse_header(dec, &io, &info) != JPEG_ERR_OK) {
        return false;
    }
    io.outbuf = out;
    return jpeg_dec_process(dec, &io) == JPEG_ERR_OK;
}

template <typename R>
bool on_thing_scaled(const R &found, int width, int height) {
    if (found.box.size() < 4 || width <= 0 || height <= 0) {
        return false;
    }
    const int box[4] = {found.box[0] * kWatchW / width, found.box[1] * kWatchH / height,
                        found.box[2] * kWatchW / width, found.box[3] * kWatchH / height};
    return on_thing(box);
}

dl::image::img_t watch_image = {};   // laatste verkleinde beeld (320x240), voor de gezichtsherkenning

float watch_people(const camera_fb_t *frame) {
    static uint8_t *rgb = nullptr;
    const int w = kWatchW;
    const int h = kWatchH;
    if (rgb == nullptr) {
        rgb = static_cast<uint8_t *>(jpeg_calloc_align(static_cast<size_t>(w) * h * 2, 16));
    }
    const int64_t t0 = esp_timer_get_time();
    if (rgb == nullptr || !decode_small(frame->buf, frame->len, rgb)) {
        return 0.f;
    }
    const int64_t t1 = esp_timer_get_time();
    dl::image::img_t image = {};
    image.data = rgb;
    image.width = static_cast<uint16_t>(w);
    image.height = static_cast<uint16_t>(h);
    image.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE;
    watch_image = image;
    float best = 0.f;
    for (const auto &person : people->run(image)) {
        if (!real_person(person, image.width, image.height)) {
            continue;
        }
        const bool still = static_person(person);
        const int box[4] = {person.box[0], person.box[1], person.box[2], person.box[3]};
        if (on_thing(box)) {
            static int64_t next_thing_log = 0;
            if (esp_timer_get_time() >= next_thing_log) {
                ESP_LOGI(TAG, "ding %.2f %d,%d %d,%d (al lang op die plek, geen mens)", person.score, box[0], box[1], box[2], box[3]);
                next_thing_log = esp_timer_get_time() + 60LL * 1000000LL;
            }
            continue;
        }
        // Er is iemand (ook stilstaand). Een stilstaande "persoon" telt pas vanaf de
        // gewone drempel mee, zodat een ding in de kamer het beeld niet bezet houdt.
        if (person.score >= (still ? kPersonMin : kPhotoPersonMin)) {
            box_presence_at = esp_timer_get_time();
        }
        if (still) {
            ESP_LOGI(TAG, "vast %.2f %d,%d %d,%d", person.score, person.box[0], person.box[1], person.box[2], person.box[3]);
            continue;
        }
        ESP_LOGI(TAG, "doos %.2f %d,%d %d,%d", person.score, person.box[0], person.box[1], person.box[2], person.box[3]);
        if (person.score > best) {
            best = person.score;
        }
    }
    static int64_t next_timing = 0;
    const int64_t t2 = esp_timer_get_time();
    if (t2 >= next_timing) {
        ESP_LOGI(TAG, "tijd: decoderen %lld ms, model %lld ms", (t1 - t0) / 1000, (t2 - t1) / 1000);
        next_timing = t2 + 60LL * 1000000LL;
    }
    return best;
}

// ---------- dezelfde persoon of iemand anders ----------
// Alleen in het geheugen: kenmerken van de laatste gezichten, na 5 minuten
// vergeten, nooit opgeslagen of verstuurd. Zo krijgt iedereen één reeks foto's
// en blijft de camera niet dezelfde persoon fotograferen.
constexpr int kSeenFaces = 16;
constexpr float kSameFace = 0.5f;                          // cosinus-gelijkenis (drempel van Espressif)
constexpr int64_t kFaceMemoryUs = 5LL * 60 * 1000 * 1000;   // dominique: 5 minuten
struct SeenFace {
    float *feat;
    int64_t at;
};
SeenFace seen_faces[kSeenFaces] = {};
int face_feat_len = 0;

enum class FaceId { None, Known, New };

// Gezicht in het laatste beeld: bekend, nieuw (en dan onthouden), of geen gezicht.
FaceId face_identity(bool remember) {
    if (faces == nullptr || face_feat == nullptr || watch_image.data == nullptr) {
        return FaceId::None;
    }
    const int64_t now = esp_timer_get_time();
    std::list<dl::detect::result_t> found = faces->run(watch_image);
    const dl::detect::result_t *face = nullptr;
    for (const auto &f : found) {
        if (f.keypoint.size() >= 10 && (face == nullptr || f.score > face->score)) {
            face = &f;
        }
    }
    if (face == nullptr) {
        return FaceId::None;
    }
    dl::TensorBase *feat = face_feat->run(watch_image, face->keypoint);
    if (feat == nullptr) {
        return FaceId::None;
    }
    if (face_feat_len == 0) {
        face_feat_len = feat->get_size();
    }
    const float *v = static_cast<const float *>(feat->data);
    float best = -1.f;
    int oldest = 0;
    for (int i = 0; i < kSeenFaces; i++) {
        SeenFace &slot = seen_faces[i];
        if (slot.feat != nullptr && now - slot.at > kFaceMemoryUs) {
            free(slot.feat);
            slot.feat = nullptr;
        }
        if (slot.feat != nullptr) {
            float sim = 0.f;
            for (int k = 0; k < face_feat_len; k++) {
                sim += slot.feat[k] * v[k];
            }
            if (sim > best) {
                best = sim;
            }
            if (sim > kSameFace) {
                slot.at = now;   // nog steeds hier: langer onthouden
            }
        }
        if (slot.feat == nullptr || (seen_faces[oldest].feat != nullptr && slot.at < seen_faces[oldest].at)) {
            oldest = i;
        }
    }
    if (best > kSameFace) {
        ESP_LOGI(TAG, "zelfde persoon (gelijkenis %.2f)", best);
        return FaceId::Known;
    }
    ESP_LOGI(TAG, "nieuw gezicht (beste gelijkenis %.2f)", best);
    if (remember) {
        SeenFace &slot = seen_faces[oldest];
        if (slot.feat == nullptr) {
            slot.feat = static_cast<float *>(heap_caps_malloc(sizeof(float) * face_feat_len, MALLOC_CAP_SPIRAM));
        }
        if (slot.feat != nullptr) {
            memcpy(slot.feat, v, sizeof(float) * face_feat_len);
            slot.at = now;
        }
    }
    return FaceId::New;
}

FaceHit look_for_faces(const camera_fb_t *frame) {
    dl::image::img_t image = {};
    image.data = frame->buf;
    image.width = static_cast<uint16_t>(frame->width);
    image.height = static_cast<uint16_t>(frame->height);
    image.pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565BE;

    FaceHit hit = {0, 0.f};
    for (const auto &face : faces->run(image)) {
        hit.count++;
        if (face.score > hit.best) {
            hit.best = face.score;
        }
    }
    return hit;
}

bool send_look(camera_fb_t *frame, const FaceHit &hit) {
    uint8_t *jpg = nullptr;
    size_t len = 0;
    const size_t rgb_bytes = static_cast<size_t>(frame->width) * static_cast<size_t>(frame->height) * 2;
    uint8_t *turned = static_cast<uint8_t *>(heap_caps_malloc(rgb_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    camera_fb_t upright = *frame;
    if (kSensorSideways && turned != nullptr && rotate90_ccw(frame->buf, frame->width, frame->height, turned)) {
        upright.buf = turned;
        upright.len = rgb_bytes;
        upright.width = frame->height;
        upright.height = frame->width;
    }
    bool encoded = upright.format == PIXFORMAT_RGB565
        && frame2jpg(&upright, 60, &jpg, &len)
        && jpg != nullptr
        && len > 100
        && jpg[0] == 0xFF
        && jpg[1] == 0xD8;
    heap_caps_free(turned);
    if (!encoded) {
        free(jpg);
        printf("LOOK_FAIL\n");
        fflush(stdout);
        return false;
    }

    printf("LOOK_BEGIN\n");
    printf("LOOK %d %.2f\n", hit.count, hit.best);
    printf("PHOTO_BEGIN %u\n", static_cast<unsigned>(len));
    fflush(stdout);
    write_base64(jpg, len);
    free(jpg);
    printf("PHOTO_END\n");
    printf("LOOK_END\n");
    fflush(stdout);
    return true;
}

bool upload_look(camera_fb_t *frame) {
    // In de grote stand is het beeld al een JPEG: zo doorsturen.
    if (frame->format == PIXFORMAT_JPEG) {
        return frame->len > 100 && frame->buf[0] == 0xFF && frame->buf[1] == 0xD8
            && upload_named("l0001.jpg", frame->buf, frame->len);
    }
    uint8_t *jpg = nullptr;
    size_t len = 0;
    const size_t rgb_bytes = static_cast<size_t>(frame->width) * static_cast<size_t>(frame->height) * 2;
    uint8_t *turned = static_cast<uint8_t *>(heap_caps_malloc(rgb_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    camera_fb_t upright = *frame;
    if (kSensorSideways && turned != nullptr && rotate90_ccw(frame->buf, frame->width, frame->height, turned)) {
        upright.buf = turned;
        upright.len = rgb_bytes;
        upright.width = frame->height;
        upright.height = frame->width;
    }
    bool encoded = upright.format == PIXFORMAT_RGB565
        && frame2jpg(&upright, 60, &jpg, &len)
        && jpg != nullptr
        && len > 100
        && jpg[0] == 0xFF
        && jpg[1] == 0xD8;
    heap_caps_free(turned);
    if (!encoded) {
        free(jpg);
        return false;
    }
    bool uploaded = upload_named("l0001.jpg", jpg, len);
    free(jpg);
    return uploaded;
}

void halt(const char *message) {
    ESP_LOGE(TAG, "%s Herstart over 5 s.", message);
    vTaskDelay(pdMS_TO_TICKS(5000));
    esp_restart();
}

void run(void *) {
    ESP_LOGI(TAG, "WinProx camera. Wacht op ARM, dan een gezicht, dan drie JPEG's.");
    if (!mount_sd()) {
        ESP_LOGW(TAG, "Kaart niet klaar. Een gezicht stuur ik wel over USB.");
    }

    faces = new HumanFaceDetect();
    if (faces == nullptr) {
        halt("Stop. Het gezichtsmodel start niet.");
    }
    ESP_LOGI(TAG, "Gezichtsmodel klaar");
    people = new PedestrianDetect();
    if (people == nullptr) {
        halt("Stop. Het personenmodel start niet.");
    }
    face_feat = new HumanFaceFeat();

    if (!start_detect()) {
        halt("Stop. De camera start niet.");
    }

    int warmup = 3;
    int64_t cooldown_until = 0;
    int64_t next_log = 0;

    while (true) {
        run_beat = esp_timer_get_time();
        // Update op afstand bezig: niet kijken, de download krijgt de processor en het geheugen.
        if (ota_camera_hold) {
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        if (wifi_job == 'l' || wifi_job == 's') {
            char job = wifi_job;
            wifi_job_busy = true;
            wifi_job = 0;
            if (job == 'l') {
                camera_fb_t *frame = esp_camera_fb_get();
                bool ok = frame != nullptr && upload_look(frame);
                if (frame != nullptr) {
                    esp_camera_fb_return(frame);
                }
                if (!ok) {
                    wifi_report_fail();
                }
            } else if (box_ready) {
                // Camera in de doos: geen kaart nodig en geen omschakeling naar het kleine
                // beeld (dat vond na een foto geen intern geheugen meer en herstartte). Zoals
                // Kijk: het grote JPEG-beeld meteen als s0001.jpg naar WinProx.
                bool ok = (camera_mode == 'b' && camera_up) || start_box_watch();
                camera_fb_t *frame = nullptr;
                for (int i = 0; ok && i < 3; i++) {      // belichting laten bijkomen
                    if (frame != nullptr) {
                        esp_camera_fb_return(frame);
                    }
                    frame = esp_camera_fb_get();
                }
                ok = ok && frame != nullptr && frame->format == PIXFORMAT_JPEG && frame->len > 100
                    && frame->buf[0] == 0xFF && frame->buf[1] == 0xD8
                    && upload_named("s0001.jpg", frame->buf, frame->len);
                if (frame != nullptr) {
                    esp_camera_fb_return(frame);
                }
                ESP_LOGI(TAG, "Cameratest foto %s", ok ? "verstuurd" : "mislukt");
                if (!ok) {
                    wifi_report_fail();
                }
            } else {
                if (!sd_ready) {
                    mount_sd();
                }
                int index = sd_ready ? next_photo_index() : -1;
                char saved_name[16] = {};
                bool ok = index > 0 && take_photo(false, 1, nullptr);
                if (ok) {
                    snprintf(saved_name, sizeof(saved_name), "p%04d.jpg", index);
                    ok = wifi_report_saved(saved_name);
                }
                if (!ok) {
                    wifi_report_fail();
                }
                if (!start_detect()) {
                    halt("Stop. Lage resolutie komt niet terug.");
                }
            }
            wifi_job_busy = false;
            warmup = 2;
            continue;
        }

        if (look_requested) {
            look_requested = false;
            camera_fb_t *frame = esp_camera_fb_get();
            if (frame == nullptr) {
                printf("LOOK_FAIL\n");
                fflush(stdout);
            } else {
                FaceHit hit = look_for_faces(frame);
                send_look(frame, hit);
                esp_camera_fb_return(frame);
            }
            continue;
        }

        if (snap_requested) {
            snap_requested = false;
            if (!take_photo(true, 1)) {
                printf("SNAP_FAIL\n");
                fflush(stdout);
            }
            if (!start_detect()) {
                halt("Stop. Lage resolutie komt niet terug.");
            }
            warmup = 2;
            continue;
        }

        if (!armed && !box_ready) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        // Buiten de schermuren (bv. 's nachts, te donker): niet kijken, niet fotograferen.
        if (box_ready && !wifi_armed && !box_in_hours()) {
            static int64_t next_note = 0;
            if (esp_timer_get_time() >= next_note) {
                ESP_LOGI(TAG, "Buiten de schermuren, camera pauzeert");
                next_note = esp_timer_get_time() + 600LL * 1000000LL;
            }
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }

        if (kBoxBigWatch && box_ready && !wifi_armed) {
            if (camera_mode != 'b' || !camera_up) {
                if (!start_box_watch()) {
                    ESP_LOGW(TAG, "Grote stand lukt niet");
                    vTaskDelay(pdMS_TO_TICKS(1000));
                    continue;
                }
                warmup = 4;   // belichting laten bijkomen
            }
            static int64_t fb_wait_log = 0;
            const int64_t w0 = esp_timer_get_time();
            camera_fb_t *big = esp_camera_fb_get();
            if (esp_timer_get_time() >= fb_wait_log) {
                ESP_LOGI(TAG, "tijd: wachten op beeld %lld ms", (esp_timer_get_time() - w0) / 1000);
                fb_wait_log = esp_timer_get_time() + 60LL * 1000000LL;
            }
            if (big == nullptr) {
                ESP_LOGW(TAG, "Geen beeld");
                vTaskDelay(pdMS_TO_TICKS(200));
                continue;
            }
            const float best = watch_people(big);
            const int64_t at = esp_timer_get_time();
            static int looks = 0;
            static int64_t minute_start = 0;
            static int64_t next_temp = 0;
            looks++;
            if (at - minute_start >= 60LL * 1000000LL) {
                box_looks_per_min = looks;
                looks = 0;
                minute_start = at;
            }
            if (at >= next_temp) {
                const float c = chip_temperature();
                if (!box_slow && c >= kHotC) {
                    box_slow = true;
                    ESP_LOGW(TAG, "Chip %.1f C: trager kijken", c);
                } else if (box_slow && c <= kCoolC) {
                    box_slow = false;
                    ESP_LOGI(TAG, "Chip %.1f C: weer normaal kijken", c);
                }
                next_temp = at + 10LL * 1000000LL;
            }
            if (at >= next_log) {
                ESP_LOGI(TAG, "personen score %.2f", best);
                next_log = at + 1000000;
            }
            bool spotted = best >= kPersonMin;
            if (warmup > 0) {
                warmup--;
                spotted = false;
            }
            // Iemand blijft in beeld: niet opnieuw fotograferen tot het beeld leeg was.
            static bool occupied = false;
            static int64_t series_at = 0;
            if (occupied && at - box_presence_at > kEmptyUs) {
                occupied = false;
                ESP_LOGI(TAG, "Beeld leeg, klaar voor de volgende");
            }
            // Gezicht zichtbaar: bekend = geen nieuwe foto's, nieuw = altijd een reeks.
            // Geen gezicht: zoals voordien (na een leeg beeld, of om de 5 minuten).
            bool allowed = false;
            static int64_t next_face_check = 0;
            if (spotted && at >= cooldown_until && box_pending_count == 0 && at >= next_face_check) {
                next_face_check = at + (occupied ? 1000000 : 0);   // bij aanwezigheid hooguit 1x per seconde
                const FaceId who = face_identity(true);
                if (who == FaceId::New) {
                    // Net na een reeks zonder gezicht: dat is wellicht dezelfde persoon; alleen onthouden.
                    allowed = !(occupied && at - series_at < 5LL * 1000 * 1000);
                } else if (who == FaceId::None) {
                    allowed = !occupied || at - series_at >= kStayRepeatUs;
                }
            } else if (occupied && at - series_at < 5LL * 1000 * 1000 && at >= next_face_check) {
                // Vlak na de foto's het gezicht nog leren, zodat dezelfde persoon later niet opnieuw telt.
                next_face_check = at + 1000000;
                face_identity(true);
            }
            if (spotted && allowed && at >= cooldown_until && box_pending_count == 0) {
                ESP_LOGI(TAG, "Mens gezien, score %.2f", best);
                // Foto 1 = dit beeld (al nagekeken), foto 2 = het volgende beeld.
                box_keep(big->buf, big->len, big->width, big->height);
                box_first_checked = true;
                esp_camera_fb_return(big);
                vTaskDelay(pdMS_TO_TICKS(kBurstGapMs));
                camera_fb_t *next = esp_camera_fb_get();
                if (next != nullptr) {
                    box_keep(next->buf, next->len, next->width, next->height);
                    esp_camera_fb_return(next);
                }
                const bool kept = box_flush();
                cooldown_until = esp_timer_get_time() + (kept ? kCooldownUs : 3 * 1000 * 1000);
                if (kept) {
                    occupied = true;
                    series_at = esp_timer_get_time();
                    box_presence_at = series_at;
                }
            } else {
                esp_camera_fb_return(big);
            }
            vTaskDelay(pdMS_TO_TICKS(box_slow ? kHotPauseMs : 20));
            continue;
        }

        // Gezichtentest (Cameratest "Wacht op gezicht") werkt op het kleine beeld.
        if (camera_mode != 'd' || !camera_up) {
            if (!start_detect()) {
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            warmup = 2;
        }
        camera_fb_t *frame = esp_camera_fb_get();
        if (frame == nullptr) {
            ESP_LOGW(TAG, "Geen beeld");
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        const bool box = box_ready && !wifi_armed;
        FaceHit hit = box ? look_for_people(frame) : look_for_faces(frame);
        // Camera in de doos: het herkenningsbeeld wordt foto 1. Omschakelen naar
        // 1024x768 duurt ~2 s; wie voorbijloopt, staat dan alleen hierop.
        if (box && hit.count > 0 && hit.best >= kPersonMin && esp_timer_get_time() >= cooldown_until
            && warmup == 0 && box_pending_count == 0) {
            uint8_t *jpg = nullptr;
            size_t jpg_len = 0;
            if (frame2jpg(frame, 85, &jpg, &jpg_len) && jpg != nullptr) {
                box_keep(jpg, jpg_len, frame->width, frame->height);
            }
            free(jpg);
        }
        esp_camera_fb_return(frame);

        int64_t now = esp_timer_get_time();
        if (now >= next_log) {
            ESP_LOGI(TAG, "%s %d score %.2f", box ? "personen" : "gezichten", hit.count, hit.best);
            next_log = now + 1000000;
        }

        bool seen = hit.count > 0 && hit.best >= (box ? kPersonMin : kFaceMin);
        if (warmup > 0) {
            warmup--;
            seen = false;
        }

        if (seen && now >= cooldown_until) {
            ESP_LOGI(TAG, "Gezicht gezien, score %.2f", hit.best);
            bool saved = false;
            sd_take();
            if (box_ready && !wifi_armed) {
                // Foto 2 in 1024x768; die blijft alleen als er nog een mens op staat.
                take_photo(false, kBurstPhotos - box_pending_count);
                saved = box_flush();
            } else if (wifi_armed) {
                wifi_job_busy = true;
                static const char *names[] = {"b0001.jpg", "b0002.jpg", "b0003.jpg"};
                saved = take_photo(false, 3, names);
                wifi_job_busy = false;
                if (!saved) {
                    wifi_report_fail();
                }
            } else {
                printf("FACE\n");
                fflush(stdout);
                saved = take_photo(true, kBurstPhotos);
                if (!saved) {
                    printf("BURST_FAIL\n");
                    fflush(stdout);
                } else {
                    printf("BURST_END\n");
                    fflush(stdout);
                }
            }
            bool back = start_detect();
            sd_give();
            if (!back) {
                halt("Stop. Lage resolutie komt niet terug.");
            }
            cooldown_until = esp_timer_get_time() + (saved ? kCooldownUs : 3 * 1000 * 1000);
            warmup = 2;
        }

        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

bool b64_decode(const char *in, const char *end, uint8_t *out, size_t out_max, size_t *out_len) {
    auto value = [](char c) -> int {
        if (c >= 'A' && c <= 'Z') {
            return c - 'A';
        }
        if (c >= 'a' && c <= 'z') {
            return c - 'a' + 26;
        }
        if (c >= '0' && c <= '9') {
            return c - '0' + 52;
        }
        if (c == '+') {
            return 62;
        }
        if (c == '/') {
            return 63;
        }
        return -1;
    };

    size_t n = 0;
    int acc = 0;
    int bits = -8;
    for (const char *p = in; p < end; p++) {
        if (*p == '=') {
            break;
        }
        int digit = value(*p);
        if (digit < 0) {
            return false;
        }
        acc = (acc << 6) + digit;
        bits += 6;
        if (bits >= 0) {
            if (n >= out_max) {
                return false;
            }
            out[n++] = static_cast<uint8_t>((acc >> bits) & 0xFF);
            bits -= 8;
        }
    }
    *out_len = n;
    return true;
}

bool wifi_started = false;
bool wifi_up = false;
SemaphoreHandle_t wifi_lock = nullptr;
volatile bool pair_busy = false;

void on_wifi_event(void *, esp_event_base_t base, int32_t id, void *data) {
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        wifi_up = true;
        ESP_LOGI(TAG, "Wifi verbonden");
        return;
    }
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_up = false;
        auto *event = static_cast<wifi_event_sta_disconnected_t *>(data);
        ESP_LOGW(TAG, "Wifi weg (reden %d), opnieuw", event->reason);
        esp_wifi_connect();
    }
}

void ensure_wifi() {
    if (wifi_started) {
        return;
    }
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGE(TAG, "NVS niet leesbaar (%s)", esp_err_to_name(err));
        return;
    }
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "NVS start mislukt (%s)", esp_err_to_name(err));
        return;
    }

    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Netif start mislukt (%s)", esp_err_to_name(err));
        return;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Eventloop start mislukt (%s)", esp_err_to_name(err));
        return;
    }
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wifi start mislukt (%s)", esp_err_to_name(err));
        return;
    }
    esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, &on_wifi_event, nullptr);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &on_wifi_event, nullptr);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_start();
    wifi_started = true;
}

bool store_wifi(const char *ssid, const char *pass) {
    nvs_handle_t handle;
    if (nvs_open("camwifi", NVS_READWRITE, &handle) != ESP_OK) {
        return false;
    }
    esp_err_t err = nvs_set_str(handle, "ssid", ssid);
    if (err == ESP_OK) {
        err = nvs_set_str(handle, "pass", pass);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err == ESP_OK;
}

void apply_wifi(const char *ssid, const char *pass) {
    if (wifi_lock == nullptr) {
        wifi_lock = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(wifi_lock, portMAX_DELAY);
    ensure_wifi();
    if (!wifi_started) {
        xSemaphoreGive(wifi_lock);
        return;
    }
    wifi_config_t cfg = {};
    strncpy(reinterpret_cast<char *>(cfg.sta.ssid), ssid, sizeof(cfg.sta.ssid) - 1);
    strncpy(reinterpret_cast<char *>(cfg.sta.password), pass, sizeof(cfg.sta.password) - 1);
    cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    esp_wifi_set_config(WIFI_IF_STA, &cfg);
    esp_wifi_connect();
    ESP_LOGI(TAG, "Wifi zoekt %s", ssid);
    xSemaphoreGive(wifi_lock);
}

void load_saved_wifi() {
    ensure_wifi();
    if (!wifi_started) {
        return;
    }
    nvs_handle_t handle;
    if (nvs_open("camwifi", NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    char ssid[33] = {};
    char pass[64] = {};
    size_t ssid_len = sizeof(ssid);
    size_t pass_len = sizeof(pass);
    esp_err_t err = nvs_get_str(handle, "ssid", ssid, &ssid_len);
    if (err == ESP_OK) {
        err = nvs_get_str(handle, "pass", pass, &pass_len);
    }
    nvs_close(handle);
    if (err == ESP_OK && ssid[0] != '\0' && pass[0] != '\0') {
        apply_wifi(ssid, pass);
    }
}

void store_box_key(const char *key) {
    nvs_handle_t handle;
    if (nvs_open("camwifi", NVS_READWRITE, &handle) != ESP_OK) {
        return;
    }
    if (nvs_set_str(handle, "key", key) == ESP_OK) {
        nvs_commit(handle);
    }
    nvs_close(handle);
}

// Antwoordbuffer in PSRAM: de statuscheck brengt ook een update mee (ondertekende url, handtekening).
constexpr int kBoxBodyCap = 2048;
char *box_body = nullptr;
int box_len = 0;

esp_err_t box_event(esp_http_client_event_t *evt) {
    if (evt->event_id == HTTP_EVENT_ON_DATA && evt->data != nullptr && box_body != nullptr
        && box_len + evt->data_len < kBoxBodyCap) {
        memcpy(box_body + box_len, evt->data, evt->data_len);
        box_len += evt->data_len;
        box_body[box_len] = '\0';
    }
    return ESP_OK;
}

// ---------- installatie via het scherm (Bluetooth) ----------

constexpr int64_t kSetupOpenUs = 2LL * 60 * 1000000;    // na "bluetooth" van WinProx
constexpr int64_t kWifiLostUs = 5LL * 60 * 1000000;     // wifi weg: weer open voor het scherm
volatile int64_t setup_open_until = 0;

struct SetupEvent {
    char kind;          // 'W' wifi, 'T' ticket
    char a[65];
    char b[65];
};
QueueHandle_t setup_queue = nullptr;

void on_ble_wifi(const char *ssid, const char *pass) {
    SetupEvent ev = {};
    ev.kind = 'W';
    strncpy(ev.a, ssid, sizeof(ev.a) - 1);
    strncpy(ev.b, pass, sizeof(ev.b) - 1);
    xQueueSend(setup_queue, &ev, 0);
    memset(&ev, 0, sizeof(ev));
}

void on_ble_ticket(const char *ticket) {
    SetupEvent ev = {};
    ev.kind = 'T';
    strncpy(ev.a, ticket, sizeof(ev.a) - 1);
    xQueueSend(setup_queue, &ev, 0);
}

// Getal uit JSON ("from":1764500000); 0 bij null of ontbrekend.
long long json_num(const char *body, const char *key) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *m = strstr(body, pat);
    if (m == nullptr) {
        return 0;
    }
    return strtoll(m + strlen(pat), nullptr, 10);
}

bool json_str(const char *body, const char *key, char *out, size_t cap) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\":\"", key);
    const char *m = strstr(body, pat);
    if (m == nullptr || cap == 0) {
        return false;
    }
    m += strlen(pat);
    size_t i = 0;
    while (*m != '\0' && *m != '"' && i + 1 < cap) {
        // JSON mag "/" als "\/" schrijven (Laravel doet dat in base64).
        if (*m == '\\' && m[1] != '\0') {
            m++;
        }
        out[i++] = *m++;
    }
    out[i] = '\0';
    return i > 0;
}

// Inschrijven bij WinProx met het ticket van het scherm. nullptr = gelukt.
const char *enroll_camera(const char *ticket) {
    static char pub[100];
    static char sig[140];
    static char body[420];
    char message[96];
    snprintf(message, sizeof(message), "winprox-enroll:%s", ticket);
    cam_public_key_b64(pub, sizeof(pub));
    if (pub[0] == '\0' || !cam_sign_b64(message, sig, sizeof(sig))) {
        return "sign_failed";
    }
    uint8_t raw[6] = {};
    esp_wifi_get_mac(WIFI_IF_STA, raw);
    snprintf(body, sizeof(body),
             "{\"ticket\":\"%s\",\"public_key\":\"%s\",\"signature\":\"%s\",\"mac\":\"%02X%02X%02X%02X%02X%02X\"}",
             ticket, pub, sig, raw[0], raw[1], raw[2], raw[3], raw[4], raw[5]);

    box_len = 0;
    box_body[0] = '\0';
    esp_http_client_config_t config = {};
    config.url = "https://winprox.app/api/v1/cameras/enroll";
    config.method = HTTP_METHOD_POST;
    config.timeout_ms = 10000;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    config.event_handler = box_event;
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        return "http_failed";
    }
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "Accept", "application/json");
    esp_http_client_set_post_field(client, body, static_cast<int>(strlen(body)));
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    if (err != ESP_OK) {
        return "http_failed";
    }
    const char *mark = strstr(box_body, "\"camera_key\":\"");
    if (status != 200 || mark == nullptr) {
        ESP_LOGW(TAG, "inschrijven geweigerd (%d) %s", status, box_body);
        return "refused";
    }
    mark += 14;
    char key[80] = {};
    size_t i = 0;
    while (*mark != '\0' && *mark != '"' && i + 1 < sizeof(key)) {
        key[i++] = *mark++;
    }
    if (strncmp(key, "wpcam_", 6) != 0) {
        return "refused";
    }
    store_box_key(key);
    cam_set_enrolled();
    char photo_key[100];
    if (json_str(box_body, "photo_key", photo_key, sizeof(photo_key))) {
        cam_photo_key_set(photo_key);
    }
    return nullptr;
}

bool has_saved_wifi() {
    nvs_handle_t handle;
    if (nvs_open("camwifi", NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    size_t len = 0;
    bool ok = nvs_get_str(handle, "ssid", nullptr, &len) == ESP_OK && len > 1;
    nvs_close(handle);
    return ok;
}

// Statuscheck met de wpcam_-sleutel: houdt "laatst gezien" bij in WinProx.
// 401 = ontkoppeld of gereset in WinProx: koppeling wissen, wifi houden,
// zodat het scherm haar opnieuw kan inschrijven.
char ota_key[80] = {};   // camerasleutel voor de download van een update

void camera_heartbeat() {
    char key[80] = {};
    nvs_handle_t handle;
    if (nvs_open("camwifi", NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    size_t len = sizeof(key);
    esp_err_t got = nvs_get_str(handle, "key", key, &len);
    nvs_close(handle);
    if (got != ESP_OK || strncmp(key, "wpcam_", 6) != 0) {
        return;
    }
    box_len = 0;
    box_body[0] = '\0';
    esp_http_client_config_t config = {};
    config.url = "https://winprox.app/api/v1/cameras/status";
    config.method = HTTP_METHOD_GET;
    config.timeout_ms = 10000;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    config.event_handler = box_event;
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        return;
    }
    esp_http_client_set_header(client, "Accept", "application/json");
    esp_http_client_set_header(client, "X-WinProx-Camera-Key", key);
    ota_add_headers(client);
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    ESP_LOGI(TAG, "statuscheck %d, fotosleutel %s, wachtrij %d, chip %.1f C, stand %c, %d beelden/min%s, intern %u blok %u",
             status, cam_has_photo_key() ? "ja" : "nee", box_queue_count, chip_temperature(),
             camera_mode != 0 ? camera_mode : '-', box_looks_per_min, box_slow ? ", trager (warm)" : "",
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
             static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)));
    if (err == ESP_OK && status == 200) {
        char photo_key[100];
        if (json_str(box_body, "photo_key", photo_key, sizeof(photo_key))) {
            cam_photo_key_set(photo_key);
        }
        char hhmm[8];
        box_on_from = json_str(box_body, "on_from", hhmm, sizeof(hhmm)) ? parse_hhmm(hhmm) : -1;
        box_on_until = json_str(box_body, "on_until", hhmm, sizeof(hhmm)) ? parse_hhmm(hhmm) : -1;
    }
    // Updates op afstand: geldig verklaren, update en venster onthouden. De cameratask
    // moet de laatste 10 s nog gelopen hebben, anders telt de nieuwe versie niet als goed.
    ota_after_status(err == ESP_OK ? status : 0, box_body, esp_timer_get_time() - run_beat < 10LL * 1000000);
    if (err == ESP_OK && status == 200) {
        strncpy(ota_key, key, sizeof(ota_key) - 1);
    }
    memset(key, 0, sizeof(key));
    if (err == ESP_OK && status == 401) {
        ESP_LOGW(TAG, "camera ontkoppeld in WinProx");
        if (nvs_open("camwifi", NVS_READWRITE, &handle) == ESP_OK) {
            nvs_erase_key(handle, "key");
            nvs_commit(handle);
            nvs_close(handle);
        }
        cam_forget_setup();
    }
}

// Bluetooth staat alleen open zolang de installatie niet af is, kort na
// "bluetooth" uit WinProx, of als de wifi 5 minuten weg is.
void setup_task(void *) {
    int64_t wifi_lost_since = 0;
    int64_t stop_at = 0;
    while (true) {
        int64_t now = esp_timer_get_time();
        if (wifi_up) {
            wifi_lost_since = 0;
        } else if (wifi_lost_since == 0) {
            wifi_lost_since = now;
        }
        bool want = !cam_is_enrolled() || !has_saved_wifi()
            || now < setup_open_until
            || (wifi_lost_since != 0 && now - wifi_lost_since > kWifiLostUs);
        if (want && !ble_setup_running()) {
            stop_at = 0;
            ble_setup_status("idle");
            ble_setup_start(on_ble_wifi, on_ble_ticket);
        } else if (!want && ble_setup_running()) {
            if (stop_at == 0) {
                stop_at = now + 3000000;    // laatste status nog laten lezen
            } else if (now > stop_at) {
                ble_setup_stop();
                stop_at = 0;
            }
        }

        SetupEvent ev;
        if (xQueueReceive(setup_queue, &ev, pdMS_TO_TICKS(1000)) != pdTRUE) {
            continue;
        }
        if (ev.kind == 'W') {
            store_wifi(ev.a, ev.b);
            apply_wifi(ev.a, ev.b);
            memset(&ev, 0, sizeof(ev));
            for (int i = 0; i < 40 && !wifi_up; i++) {
                vTaskDelay(pdMS_TO_TICKS(500));
            }
            ble_setup_status(wifi_up ? "wifi_ok" : "wifi_fail");
        } else if (ev.kind == 'T') {
            if (!wifi_up) {
                ble_setup_status("enroll_fail");
                continue;
            }
            const char *err = enroll_camera(ev.a);
            ble_setup_status(err == nullptr ? "enrolled" : "enroll_fail");
            ESP_LOGI(TAG, "%s", err == nullptr ? "camera ingeschreven" : err);
        }
    }
}

void claim_code(const char *code) {
    if (!wifi_up) {
        printf("PAIR_NOWIFI\n");
        fflush(stdout);
        return;
    }

    uint8_t mac[6] = {};
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) != ESP_OK) {
        printf("PAIR_FAIL\n");
        fflush(stdout);
        return;
    }

    char hint[13];
    snprintf(hint, sizeof(hint), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    char body[96];
    snprintf(body, sizeof(body), "{\"code\":\"%s\",\"device_hint\":\"%s\"}", code, hint);

    esp_http_client_config_t config = {};
    config.url = "https://winprox.app/api/v1/cameras/claim";
    config.method = HTTP_METHOD_POST;
    config.timeout_ms = 10000;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        printf("PAIR_FAIL\n");
        fflush(stdout);
        return;
    }
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_post_field(client, body, static_cast<int>(strlen(body)));
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    printf("%s\n", err == ESP_OK && status == 201 ? "PAIR_OK" : "PAIR_FAIL");
    fflush(stdout);
}

struct PairJob {
    char code[9];
};

void pair_task(void *arg) {
    auto *job = static_cast<PairJob *>(arg);
    claim_code(job->code);
    pair_busy = false;
    vTaskDelete(nullptr);
}

void start_pair(const char *raw) {
    if (pair_busy) {
        printf("PAIR_FAIL\n");
        fflush(stdout);
        return;
    }
    char clean[9] = {};
    size_t n = 0;
    for (const char *p = raw; *p != '\0' && n < 8; p++) {
        if (*p == '-' || *p == ' ') {
            continue;
        }
        char c = *p;
        if (c >= 'a' && c <= 'z') {
            c = static_cast<char>(c - 'a' + 'A');
        }
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z'))) {
            printf("PAIR_FAIL\n");
            fflush(stdout);
            return;
        }
        clean[n++] = c;
    }
    if (n != 8) {
        printf("PAIR_FAIL\n");
        fflush(stdout);
        return;
    }

    static PairJob job;
    memcpy(job.code, clean, sizeof(job.code));
    pair_busy = true;
    if (xTaskCreate(pair_task, "pair", 12 * 1024, &job, 4, nullptr) != pdPASS) {
        pair_busy = false;
        printf("PAIR_FAIL\n");
        fflush(stdout);
    }
}

bool ssid_visible(const uint8_t *ssid) {
    int len = 0;
    while (len < 32 && ssid[len] != 0) {
        if (ssid[len] < 32 || ssid[len] == 127) {
            return false;
        }
        len++;
    }
    return len > 0;
}

void scan_networks() {
    ensure_wifi();
    if (!wifi_started) {
        printf("SCAN_FAIL\n");
        fflush(stdout);
        return;
    }
    wifi_scan_config_t config = {};
    esp_err_t err = esp_wifi_scan_start(&config, true);
    if (err != ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(400));
        err = esp_wifi_scan_start(&config, true);
    }
    if (err != ESP_OK) {
        printf("SCAN_FAIL\n");
        fflush(stdout);
        return;
    }
    uint16_t count = 20;
    auto *records = static_cast<wifi_ap_record_t *>(calloc(count, sizeof(wifi_ap_record_t)));
    if (records == nullptr || esp_wifi_scan_get_ap_records(&count, records) != ESP_OK) {
        free(records);
        printf("SCAN_FAIL\n");
        fflush(stdout);
        return;
    }
    for (uint16_t i = 1; i < count; i++) {
        wifi_ap_record_t current = records[i];
        uint16_t j = i;
        while (j > 0 && records[j - 1].rssi < current.rssi) {
            records[j] = records[j - 1];
            j--;
        }
        records[j] = current;
    }
    printf("SCAN_BEGIN\n");
    for (uint16_t i = 0; i < count; i++) {
        if (!ssid_visible(records[i].ssid)) {
            continue;
        }
        bool seen = false;
        for (uint16_t j = 0; j < i; j++) {
            if (strcmp(reinterpret_cast<char *>(records[j].ssid), reinterpret_cast<char *>(records[i].ssid)) == 0) {
                seen = true;
                break;
            }
        }
        if (!seen) {
            printf("SSID %s\n", reinterpret_cast<char *>(records[i].ssid));
        }
    }
    printf("SCAN_END\n");
    fflush(stdout);
    free(records);
}

void handle_wifi_line(char *line) {
    if (strcmp(line, "OTA PAUZE") == 0) {
        ota_pause();
        printf("OTA_PAUZE\n");
        fflush(stdout);
        return;
    }
    if (strncmp(line, "PAIR ", 5) == 0) {
        start_pair(line + 5);
        return;
    }
    if (strcmp(line, "SDTEST") == 0) {
        // 100 KB in stukken van 4 KB, zonder camera of versleuteling.
        sd_take();
        static uint8_t buf[4096];
        memset(buf, 0xA5, sizeof(buf));
        int64_t t0 = esp_timer_get_time();
        FILE *f = fopen("/sdcard/sdtest.bin", "wb");
        int written = 0;
        for (int i = 0; f != nullptr && i < 25; i++) {
            if (fwrite(buf, 1, sizeof(buf), f) != sizeof(buf)) {
                break;
            }
            written += sizeof(buf);
            vTaskDelay(1);
        }
        if (f != nullptr) {
            fclose(f);
        }
        unlink("/sdcard/sdtest.bin");
        sd_give();
        printf("SDTEST %d bytes in %lld ms\n", written, (esp_timer_get_time() - t0) / 1000);
        fflush(stdout);
        return;
    }
    if (strcmp(line, "RESET") == 0) {
        // Installatie opnieuw: wifi, sleutel, gepind scherm en inschrijving weg.
        // Het eigen sleutelpaar blijft, zodat WinProx dezelfde camera herkent.
        nvs_handle_t handle;
        if (nvs_open("camwifi", NVS_READWRITE, &handle) == ESP_OK) {
            nvs_erase_all(handle);
            nvs_commit(handle);
            nvs_close(handle);
        }
        cam_forget_setup();
        printf("RESET_OK\n");
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
        return;
    }
    if (strcmp(line, "ARM") == 0) {
        armed = true;
        printf("ARM_OK\n");
        fflush(stdout);
        return;
    }
    if (strcmp(line, "LOOK") == 0) {
        look_requested = true;
        return;
    }
    if (strcmp(line, "SNAP") == 0) {
        snap_requested = true;
        return;
    }
    if (strcmp(line, "SCAN") == 0) {
        wifi_job_busy = true;
        scan_networks();
        wifi_job_busy = false;
        return;
    }
    if (strncmp(line, "WSET ", 5) != 0) {
        return;
    }
    char *ssid_b64 = line + 5;
    char *pass_b64 = strchr(ssid_b64, ' ');
    if (pass_b64 == nullptr) {
        printf("WSET_FAIL\n");
        fflush(stdout);
        return;
    }
    *pass_b64 = '\0';
    pass_b64++;
    uint8_t ssid_raw[33] = {};
    uint8_t pass_raw[64] = {};
    size_t ssid_len = 0;
    size_t pass_len = 0;
    bool ok = b64_decode(ssid_b64, ssid_b64 + strlen(ssid_b64), ssid_raw, 32, &ssid_len)
        && b64_decode(pass_b64, pass_b64 + strlen(pass_b64), pass_raw, 63, &pass_len)
        && ssid_len > 0
        && pass_len >= 8;
    if (!ok) {
        printf("WSET_FAIL\n");
        fflush(stdout);
        return;
    }
    ssid_raw[ssid_len] = 0;
    pass_raw[pass_len] = 0;
    if (!store_wifi(reinterpret_cast<char *>(ssid_raw), reinterpret_cast<char *>(pass_raw))) {
        printf("WSET_FAIL\n");
        fflush(stdout);
        return;
    }
    apply_wifi(reinterpret_cast<char *>(ssid_raw), reinterpret_cast<char *>(pass_raw));
    printf("WSET_OK\n");
    fflush(stdout);
}

void wifi_command_task(void *) {
    setvbuf(stdin, nullptr, _IONBF, 0);
    char line[256];
    size_t n = 0;
    while (true) {
        int ch = getchar();
        if (ch < 0) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (ch == '\r') {
            continue;
        }
        if (ch != '\n') {
            if (n + 1 < sizeof(line)) {
                line[n++] = static_cast<char>(ch);
            }
            continue;
        }
        line[n] = '\0';
        n = 0;
        handle_wifi_line(line);
    }
}

struct HttpBuf {
    char *data;
    int cap;
    int len;
};

esp_err_t http_collect(esp_http_client_event_t *evt) {
    if (evt->event_id != HTTP_EVENT_ON_DATA || evt->user_data == nullptr || evt->data_len <= 0) {
        return ESP_OK;
    }
    auto *buf = static_cast<HttpBuf *>(evt->user_data);
    int room = buf->cap - buf->len - 1;
    int n = evt->data_len < room ? evt->data_len : room;
    if (n > 0) {
        memcpy(buf->data + buf->len, evt->data, static_cast<size_t>(n));
        buf->len += n;
        buf->data[buf->len] = '\0';
    }
    return ESP_OK;
}

bool card_name_ok(const char *name) {
    if (name == nullptr || strlen(name) != 9) {
        return false;
    }
    if (name[0] != 'p' || name[5] != '.' || name[6] != 'j' || name[7] != 'p' || name[8] != 'g') {
        return false;
    }
    for (int i = 1; i <= 4; i++) {
        if (name[i] < '0' || name[i] > '9') {
            return false;
        }
    }
    return true;
}

int card_exchange(const char *url, esp_http_client_method_t method, const char *content_type, const uint8_t *body, int body_len, const char *file_name, char *response, int response_cap) {
    HttpBuf buf{response, response_cap, 0};
    if (response_cap > 0) {
        response[0] = '\0';
    }
    esp_http_client_config_t config = {};
    config.url = url;
    config.method = method;
    config.timeout_ms = 20000;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    config.event_handler = http_collect;
    config.user_data = &buf;
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        return -1;
    }
    if (content_type != nullptr) {
        esp_http_client_set_header(client, "Content-Type", content_type);
    }
    if (file_name != nullptr) {
        esp_http_client_set_header(client, "X-WinProx-File", file_name);
    }
    if (body != nullptr && body_len > 0) {
        esp_http_client_set_post_field(client, reinterpret_cast<const char *>(body), body_len);
    }
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    if (err != ESP_OK) {
        return -1;
    }
    return status;
}

bool upload_named(const char *name, const uint8_t *data, size_t len) {
    if (name == nullptr || data == nullptr || len < 4 || len > 1500000 || device_mac[0] == '\0' || !wifi_up) {
        return false;
    }
    char url[128];
    snprintf(url, sizeof(url), "https://winprox.app/api/v1/cameras/card/%s/file", device_mac);
    char response[128];
    int status = card_exchange(url, HTTP_METHOD_POST, "application/octet-stream", data, static_cast<int>(len), name, response, sizeof(response));
    return status == 200;
}

bool wifi_report_saved(const char *name) {
    if (name == nullptr || device_mac[0] == '\0' || !wifi_up) {
        return false;
    }
    char url[140];
    snprintf(url, sizeof(url), "https://winprox.app/api/v1/cameras/card/%s/saved", device_mac);
    char body[40];
    snprintf(body, sizeof(body), "{\"name\":\"%s\"}", name);
    char response[64];
    int status = card_exchange(url, HTTP_METHOD_POST, "application/json", reinterpret_cast<const uint8_t *>(body), static_cast<int>(strlen(body)), nullptr, response, sizeof(response));
    return status == 200;
}

void wifi_report_fail() {
    if (device_mac[0] == '\0' || !wifi_up) {
        return;
    }
    char url[128];
    snprintf(url, sizeof(url), "https://winprox.app/api/v1/cameras/card/%s/fail", device_mac);
    char response[64];
    card_exchange(url, HTTP_METHOD_POST, nullptr, nullptr, 0, nullptr, response, sizeof(response));
}

bool card_next(const char *body, char *name, size_t name_cap) {
    const char *p = strstr(body, "\"next\":");
    if (p == nullptr) {
        return false;
    }
    p += 7;
    while (*p == ' ') {
        p++;
    }
    if (strncmp(p, "null", 4) == 0) {
        name[0] = '\0';
        return true;
    }
    if (*p != '"') {
        return false;
    }
    p++;
    size_t i = 0;
    while (*p != '\0' && *p != '"' && i + 1 < name_cap) {
        name[i++] = *p++;
    }
    name[i] = '\0';
    return card_name_ok(name);
}

void card_build_list(char *json, size_t cap) {
    snprintf(json, cap, "{\"files\":[");
    if (!sd_ready) {
        strlcat(json, "]}", cap);
        return;
    }
    DIR *dir = opendir("/sdcard");
    if (dir == nullptr) {
        strlcat(json, "]}", cap);
        return;
    }
    bool first = true;
    int count = 0;
    while (dirent *ent = readdir(dir)) {
        if (!card_name_ok(ent->d_name) || count >= 50) {
            continue;
        }
        char path[40];
        snprintf(path, sizeof(path), "/sdcard/%s", ent->d_name);
        struct stat st {};
        if (stat(path, &st) != 0 || st.st_size <= 0 || st.st_size > 1500000) {
            continue;
        }
        char item[48];
        snprintf(item, sizeof(item), "%s{\"name\":\"%s\",\"bytes\":%ld}", first ? "" : ",", ent->d_name, static_cast<long>(st.st_size));
        if (strlen(json) + strlen(item) + 3 >= cap) {
            break;
        }
        strlcat(json, item, cap);
        first = false;
        count++;
    }
    closedir(dir);
    strlcat(json, "]}", cap);
}

bool card_upload(const char *base, const char *name, char *response, int response_cap) {
    if (!card_name_ok(name)) {
        return false;
    }
    char path[40];
    snprintf(path, sizeof(path), "/sdcard/%s", name);
    FILE *file = fopen(path, "rb");
    if (file == nullptr) {
        return false;
    }
    if (fseek(file, 0, SEEK_END) != 0) {
        fclose(file);
        return false;
    }
    long size = ftell(file);
    if (size <= 0 || size > 1500000 || fseek(file, 0, SEEK_SET) != 0) {
        fclose(file);
        return false;
    }
    auto *buf = static_cast<uint8_t *>(heap_caps_malloc(static_cast<size_t>(size), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (buf == nullptr) {
        fclose(file);
        return false;
    }
    size_t got = fread(buf, 1, static_cast<size_t>(size), file);
    fclose(file);
    if (got != static_cast<size_t>(size)) {
        free(buf);
        return false;
    }
    char url[128];
    snprintf(url, sizeof(url), "%s/file", base);
    int status = card_exchange(url, HTTP_METHOD_POST, "application/octet-stream", buf, static_cast<int>(size), name, response, response_cap);
    free(buf);
    return status == 200;
}

void card_task(void *) {
    char response[256];
    char mac[13] = {};
    bool ble_was_armed = false;
    while (true) {
        // Wachter: de cameratask moet starten en blijven lopen. Op 4/12 startte ze na een
        // Bluetooth-installatie niet: online, maar 0 beelden per minuut tot een herstart.
        const int64_t up = esp_timer_get_time();
        if ((run_beat == 0 && up > 90LL * 1000000) || (run_beat != 0 && up - run_beat > 180LL * 1000000)) {
            ESP_LOGE(TAG, "Cameratask %s, herstart", run_beat == 0 ? "niet gestart" : "staat stil");
            vTaskDelay(pdMS_TO_TICKS(200));
            esp_restart();
        }
        if (!wifi_up) {
            // Wifi komt via setup_task (Bluetooth van het scherm).
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        if (mac[0] == '\0') {
            uint8_t raw[6] = {};
            if (esp_wifi_get_mac(WIFI_IF_STA, raw) != ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
            snprintf(mac, sizeof(mac), "%02X%02X%02X%02X%02X%02X", raw[0], raw[1], raw[2], raw[3], raw[4], raw[5]);
            memcpy(device_mac, mac, sizeof(device_mac));
        }
        static bool sntp_started = false;
        if (!sntp_started) {
            setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);   // schermuren zijn lokale tijd
            tzset();
            esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
            esp_sntp_setservername(0, "pool.ntp.org");
            esp_sntp_init();
            sntp_started = true;
        }
        box_ready = cam_is_enrolled() && cam_has_photo_key();
        // Nieuwe tijdelijke fotosleutel per kwartier, hier en niet in de cameratask.
        if (box_ready && !cam_seal_ready(15LL * 60 * 1000000)) {
            cam_seal_prepare();
        }
        if (box_ready && box_queue_count > 0) {
            static char upload_key[80] = {};
            nvs_handle_t key_handle;
            size_t key_len = sizeof(upload_key);
            if (nvs_open("camwifi", NVS_READONLY, &key_handle) == ESP_OK) {
                if (nvs_get_str(key_handle, "key", upload_key, &key_len) == ESP_OK) {
                    upload_box_queue(upload_key);
                }
                nvs_close(key_handle);
            }
        }
        static int64_t next_beat = 0;
        if (cam_is_enrolled() && esp_timer_get_time() >= next_beat) {
            next_beat = esp_timer_get_time() + 60LL * 1000000LL;
            camera_heartbeat();
        }
        ota_tick(mac, ota_key);
        if (wifi_job_busy) {
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        char base[96];
        snprintf(base, sizeof(base), "https://winprox.app/api/v1/cameras/card/%s", mac);
        int status = card_exchange(base, HTTP_METHOD_GET, nullptr, nullptr, 0, nullptr, response, sizeof(response));
        if (status == 200 && wifi_job == 0) {
            bool want_ble = strstr(response, "\"bluetooth\":true") != nullptr;
            if (want_ble && !ble_was_armed) {
                ble_was_armed = true;
                setup_open_until = esp_timer_get_time() + kSetupOpenUs;
            } else if (!want_ble) {
                ble_was_armed = false;
            }
            if (strstr(response, "\"pull\":\"snap\"") != nullptr) {
                wifi_job = 's';
            } else if (strstr(response, "\"pull\":\"look\"") != nullptr) {
                wifi_job = 'l';
            } else if (strstr(response, "\"pull\":\"arm\"") != nullptr) {
                armed = true;
                wifi_armed = true;
            } else if (wifi_armed) {
                armed = false;
                wifi_armed = false;
            }
        }
        if (status != 200 || strstr(response, "\"pull\":\"files\"") == nullptr) {
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        auto *json = static_cast<char *>(heap_caps_malloc(4096, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (json == nullptr) {
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        card_build_list(json, 4096);
        char list_url[110];
        snprintf(list_url, sizeof(list_url), "%s/list", base);
        status = card_exchange(list_url, HTTP_METHOD_POST, "application/json", reinterpret_cast<const uint8_t *>(json), static_cast<int>(strlen(json)), nullptr, response, sizeof(response));
        free(json);
        if (status != 200) {
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        char name[16];
        while (card_next(response, name, sizeof(name)) && name[0] != '\0') {
            if (!card_upload(base, name, response, sizeof(response))) {
                break;
            }
        }
        printf("Kaart verstuurd\n");
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

}  // namespace

extern "C" void app_main(void) {
    box_body = static_cast<char *>(heap_caps_calloc(1, kBoxBodyCap, MALLOC_CAP_SPIRAM));
    mount_sd();
    sd_lock = xSemaphoreCreateMutex();
    box_queue_lock = xSemaphoreCreateMutex();
    load_saved_wifi();
    cam_identity_init();
    ota_boot();
    setup_queue = xQueueCreate(4, sizeof(SetupEvent));
    // Cameratask eerst: haar stack (32 KB intern) moet er zijn voordat Bluetooth (setup)
    // geheugen neemt. Lukt een task niet, dan herstarten in plaats van stil verder.
    struct TaskSpec {
        TaskFunction_t fn;
        const char *name;
        uint32_t stack;
        UBaseType_t prio;
        BaseType_t core;
    };
    const TaskSpec tasks[] = {
        {run, "camera", 32 * 1024, 5, 1},
        {card_task, "card", 16 * 1024, 3, 0},
        {wifi_command_task, "wificmd", 8192, 4, 0},
        {setup_task, "setup", 8192, 4, 0},
    };
    for (const TaskSpec &t : tasks) {
        if (xTaskCreatePinnedToCore(t.fn, t.name, t.stack, nullptr, t.prio, nullptr, t.core) != pdPASS) {
            ESP_LOGE(TAG, "Task %s start niet (intern vrij %u, grootste blok %u), herstart", t.name,
                     static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
                     static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)));
            vTaskDelay(pdMS_TO_TICKS(2000));
            esp_restart();
        }
    }
}
