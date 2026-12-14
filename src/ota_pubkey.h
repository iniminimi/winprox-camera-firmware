#pragma once

// Publieke sleutel (ECDSA P-256) voor OTA-handtekeningen. Dezelfde sleutel als de D1S
// (src/ota_pubkey.h in winprox-clock, config/ota.php in WinProx). Test-builds
// (WPX_OTA_TEST_KEY) kennen alleen de test-sleutel. Privésleutels staan niet in git.
#if defined(WPX_OTA_TEST_KEY)
static const char OTA_PUBKEY_PEM[] =
    "-----BEGIN PUBLIC KEY-----\n"
    "MFkwEwYHKoZIzj0CAQYIKoZIzj0DAQcDQgAEGRzLbDc2s8b2TYr5o3ZO21nR3v87\n"
    "oeoFFa61zFO5Gthtt4IpT5Ce/lt4tfBLxyKxD+OqsgmYobRU0zEgYBgSwA==\n"
    "-----END PUBLIC KEY-----\n";
#else
static const char OTA_PUBKEY_PEM[] =
    "-----BEGIN PUBLIC KEY-----\n"
    "MFkwEwYHKoZIzj0CAQYIKoZIzj0DAQcDQgAE8ZcJiXBfvmh5NjyRuEtpq3F3gAhY\n"
    "ZV7Cn892KPuQzE+tcPVbrpFaBod8yvI7fN1iBvMNiwUsIRYojB2s8FuFrQ==\n"
    "-----END PUBLIC KEY-----\n";
#endif
