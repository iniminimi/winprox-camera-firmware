#pragma once

// Updates op afstand (OTA) voor de camera, zoals de D1S (docs/ota.md in winprox-clock).
//
// 1. Het antwoord op de statuscheck geeft eventueel een update (versie, url, grootte,
//    sha256, handtekening), een venster en een terugzet-opdracht. ota_after_status() onthoudt die.
// 2. ota_tick() downloadt alleen binnen het venster. De cameratask pauzeert dan
//    (ota_camera_hold), schrijft naar de andere plaats en controleert grootte, beeld,
//    sha256, ECDSA P-256-handtekening (ota_pubkey.h), project_name en versie.
// 3. Na de herstart staat het beeld op "pending verify". De eerste statuscheck 200 met
//    een draaiende cameratask maakt het geldig. Geen statuscheck 200 binnen 60 minuten,
//    of een crash daarvoor: terug naar de vorige versie.
// 4. Het resultaat gaat mee in de volgende statuscheck (X-WinProx-Ota-Result).

#include "esp_http_client.h"

#include <stdint.h>

// Waar staat de cameratask? main zet dit; tijdens de download pauzeert ze.
extern volatile bool ota_camera_hold;

void ota_boot();
// Headers op de statuscheck: versie, variant, plaats en resultaat van de vorige update.
void ota_add_headers(esp_http_client_handle_t client);
// Na elke statuscheck. camera_alive = de cameratask liep de laatste seconden nog.
void ota_after_status(int status, const char *body, bool camera_alive);
// In de lus van card_task. mac = 12 hoofdletter-hex, key = camerasleutel (wpcam_...).
void ota_tick(const char *mac, const char *key);
bool ota_busy();
// Seriële opdracht "OTA PAUZE" (toesteltest): geen update tot de volgende herstart.
void ota_pause();
const char *ota_version();
