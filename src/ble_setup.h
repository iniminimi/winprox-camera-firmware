#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Installatie via het klokscherm in dezelfde doos. De camera is de
// Bluetooth-peripheral; het scherm zoekt haar en schrijft versleuteld.
//
// Info      (lezen)   : publieke sleutel (65) + nonce van deze verbinding (16)
// Provision (schrijven): schermsleutel (65) + iv (12) + tag (16) + versleuteld
//                       'W' ssid \0 wachtwoord \0   of   'T' ticket \0
// Status    (notify)  : idle, wifi_ok, wifi_fail, enrolled, enroll_fail, err_auth, err_screen
//
// Sessiesleutel = SHA-256(ECDH(camera, scherm) || nonce). Alleen de camera
// met de privésleutel kan lezen wat het scherm stuurt; het wachtwoord komt
// nooit in de log.

typedef void (*ble_setup_wifi_cb)(const char *ssid, const char *pass);
typedef void (*ble_setup_ticket_cb)(const char *ticket);

// Sleutelpaar laden of de eerste keer maken (NVS "camid"). Na nvs_flash_init.
bool cam_identity_init(void);
const uint8_t *cam_public_key(void);          // 65 bytes, 0x04 || X || Y
void cam_public_key_b64(char *out, size_t cap);
void cam_short_id(char *out, size_t cap);      // "ABCD-1234"
// ECDSA P-256 / SHA-256, DER, base64.
bool cam_sign_b64(const char *message, char *out, size_t cap);

bool cam_is_enrolled(void);
void cam_set_enrolled(void);
// Alles wissen behalve het sleutelpaar: gepinde schermsleutel en inschrijving.
void cam_forget_setup(void);

// Publieke sleutel van WinProx voor de foto's (base64, 65 bytes). Bewaard in NVS.
void cam_photo_key_set(const char *b64);
bool cam_has_photo_key(void);
// "WPX1" | tijdelijke sleutel (65) | iv (12) | tag (16) | AES-256-GCM(jpeg).
// Alleen WinProx kan dit openen. Geeft een buffer in PSRAM terug (free()).
uint8_t *cam_seal_photo(const uint8_t *jpeg, size_t len, size_t *out_len);
// Maakt de tijdelijke sleutel voor de volgende reeks op voorhand (traag).
bool cam_seal_prepare(void);
bool cam_seal_ready(int64_t max_age_us);

void ble_setup_start(ble_setup_wifi_cb on_wifi, ble_setup_ticket_cb on_ticket);
void ble_setup_status(const char *status);
// Bluetooth volledig uit; geeft het geheugen terug.
void ble_setup_stop(void);
bool ble_setup_running(void);
