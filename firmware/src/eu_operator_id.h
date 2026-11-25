// EU (EASA) operator registration number validation, per ASD-STAN EN 4709-002.
//
// The number on an EASA registration has 16 public characters plus 3 secret
// characters after a dash:  CCC + 12 operator chars + 1 checksum + "-" + 3 secret
//   e.g. FIN87astrdge12k8-xyz   (EASA's published example)
//
// The checksum is Luhn mod-36 over the 12 operator chars followed by the 3
// secret chars (country code excluded). Only the 16 public characters may be
// broadcast; the secret exists so a typo in the public part can be detected.
//
// Header-only, plain C, no Arduino deps: used by the firmware and by
// firmware/test/test_remoteid.c on the host.
#pragma once
#include <ctype.h>
#include <string.h>

typedef enum {
    EUOPID_OK = 0,
    EUOPID_ERR_FORMAT,     // not "CCC" + 13 alnum + "-" + 3 alnum (20 chars)
    EUOPID_ERR_CHECKSUM,   // well-formed, but the checksum char doesn't match
} euopid_result_t;

#define EUOPID_PUBLIC_LEN 16
#define EUOPID_FULL_LEN   20

static inline int euopid_b36(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    c = (char)tolower((unsigned char)c);
    if (c >= 'a' && c <= 'z') return c - 'a' + 10;
    return -1;
}

// Luhn mod-36 check character for the given string (all chars must be alnum).
static inline char euopid_checksum(const char *s, size_t n)
{
    int factor = 2, sum = 0;
    for (size_t i = n; i-- > 0;) {
        int addend = factor * euopid_b36(s[i]);
        factor = (factor == 2) ? 1 : 2;
        sum += addend / 36 + addend % 36;
    }
    return "0123456789abcdefghijklmnopqrstuvwxyz"[(36 - sum % 36) % 36];
}

static inline const char *euopid_strerror(euopid_result_t r)
{
    switch (r) {
    case EUOPID_OK:           return "ok";
    case EUOPID_ERR_FORMAT:   return "format (expected CCC + 13 chars + '-' + 3 secret, e.g. FIN87astrdge12k8-xyz)";
    case EUOPID_ERR_CHECKSUM: return "checksum mismatch (typo in the ID or the 3 secret chars)";
    }
    return "?";
}

// Validate a full operator number (with secret). Leading/trailing whitespace
// is ignored. On EUOPID_OK, writes the 16-char public part to out (country
// upper-case, rest lower-case, NUL-terminated); the secret is never copied.
static inline euopid_result_t euopid_validate(const char *in, char out[EUOPID_PUBLIC_LEN + 1])
{
    if (!in) return EUOPID_ERR_FORMAT;
    while (*in && isspace((unsigned char)*in)) in++;
    size_t len = strlen(in);
    while (len && isspace((unsigned char)in[len - 1])) len--;
    if (len != EUOPID_FULL_LEN || in[EUOPID_PUBLIC_LEN] != '-') return EUOPID_ERR_FORMAT;

    for (int i = 0; i < 3; i++)
        if (!isalpha((unsigned char)in[i])) return EUOPID_ERR_FORMAT;
    for (int i = 3; i < EUOPID_FULL_LEN; i++)
        if (i != EUOPID_PUBLIC_LEN && euopid_b36(in[i]) < 0) return EUOPID_ERR_FORMAT;

    char body[15];                       // 12 operator chars + 3 secret chars
    memcpy(body, in + 3, 12);
    memcpy(body + 12, in + EUOPID_PUBLIC_LEN + 1, 3);
    if (euopid_checksum(body, sizeof(body)) != (char)tolower((unsigned char)in[15]))
        return EUOPID_ERR_CHECKSUM;

    for (int i = 0; i < EUOPID_PUBLIC_LEN; i++)
        out[i] = (char)(i < 3 ? toupper((unsigned char)in[i]) : tolower((unsigned char)in[i]));
    out[EUOPID_PUBLIC_LEN] = 0;
    return EUOPID_OK;
}
