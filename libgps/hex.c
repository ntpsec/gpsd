/*
 * This file is Copyright 2010 by the GPSD project
 * SPDX-License-Identifier: BSD-2-clause
 */

#include "../include/gpsd_config.h"   // must be before all includes

#include <assert.h>
#include <string.h>

#include "../include/gpsd.h"

/*
 * gpsd_packetdump()
 *
 * if binbuf is printable, just return a copy of it
 * otherwise) convert a binary string to a hex string and return that
 *
 * *scbuf   -- the buffer to fill with hex
 * scbuflen -- sizeof(scbuf)
 * *binbuf  -- the binary to convert to hex and place in scbuf
 * binbuflen -- sizeof(binbuf)
 *
 * scbuflen needs to be 2x binbuflen to hold the hex conversion
 */

const char *gpsd_packetdump(char *scbuf, size_t scbuflen,
                            const unsigned char *binbuf,
                            size_t binbuflen)
{
    const unsigned char *cp;

    if (NULL == binbuf ||
        0 == binbuflen ||
        0 == scbuflen) {
        return "";
    }
    for (cp = binbuf; cp < binbuf + binbuflen; cp++) {
        if (!ISPRINT(*cp)) {
            // some non-printable, do it the hard way.
            return gps_hexdump(scbuf, scbuflen, binbuf, binbuflen);
        }
    }
    // all printable
    memcpy(scbuf, binbuf, binbuflen);
    scbuf[binbuflen] = '\0';    // paranoia
    return (const char *)scbuf;
}

/* gps_hexdump()
 * convert binary in binbuf, of length binbuflen
 * into hex string at scbuf of length scbuflen
 *
 * Return scbuf
 */
const char *gps_hexdump(char *scbuf, size_t scbuflen,
                        const unsigned char *binbuf, size_t binbuflen)
{
    size_t i, j = 0;
    size_t len =
        (size_t)((binbuflen >
                  MAX_PACKET_LENGTH) ? MAX_PACKET_LENGTH : binbuflen);
    const char *hexchar = "0123456789abcdef";

    if (NULL == binbuf ||
        0 == binbuflen) {
        scbuf[0] = '\0';
        return scbuf;
    }

    for (i = 0; i < len && j < (scbuflen - 3); i++) {
        scbuf[j++] = hexchar[(binbuf[i] >> 4) & 0x0f];
        scbuf[j++] = hexchar[binbuf[i] & 0x0f];
    }
    scbuf[j] = '\0';
    return scbuf;
}

/* hex2byte() convert two hex chars from s[0] and s[1], to unsigned
 *
 * return: converted value as unsigned, *ok == true
 *         If invalid char found, *ok == false
 */
unsigned hex2byte(const unsigned char *s, bool *ok)
{
    unsigned a, b;

    a = s[0] & 0xff;
    b = s[1] & 0xff;

    if ((a >= 'a') &&
        (a <= 'f')) {
        a = a + 10 - 'a';
    } else if ((a >= 'A') &&
               (a <= 'F')) {
        a = a + 10 - 'A';
    } else if ((a >= '0') &&
               (a <= '9')) {
        a -= '0';
    } else {
        *ok = false;
        return 0;
    }

    if ((b >= 'a') &&
        (b <= 'f')) {
        b = b + 10 - 'a';
    } else if ((b >= 'A') &&
               (b <= 'F')) {
        b = b + 10 - 'A';
    } else if ((b >= '0') &&
               (b <= '9')) {
        b -= '0';
    } else {
        *ok = false;
        return 0;
    }

    *ok = true;
    return ((a << 4) + b);
}

// hex2bin source string to destination - destination can be same as source
ssize_t gps_hexpack(const char *src, unsigned char *dst, size_t dst_len)
{
    ssize_t i, j;

    (void)memset(dst, '\0', dst_len);
    j = strnlen(src, BUFSIZ) / 2;
    if ((1 > j) ||
        ((size_t)j > dst_len)) {
        return -2;
    }

    for (i = 0; i < j; i++) {
        unsigned k;
        bool ok;

        k = hex2byte((const unsigned char *)src + i * 2, &ok);
        if (!ok) {
            return -1;
        }
        dst[i] = (char)(k & 0xff);
    }
    return j;
}


// interpret C-style hex escapes
ssize_t hex_escapes(char *cooked, const char *raw)
{
    char c, *cookend;

    for (cookend = cooked; *raw != '\0'; raw++) {
        if ('\\' != *raw) {
            // not an escape, just copy thje character
            *cookend++ = *raw;
            continue;
        }
        switch (*++raw) {
        case 'b':
            *cookend++ = '\b';
            break;
        case 'e':
            *cookend++ = '\x1b';
            break;
        case 'f':
            *cookend++ = '\f';
            break;
        case 'n':
            *cookend++ = '\n';
            break;
        case 'r':
            *cookend++ = '\r';
            break;
        case 't':
            *cookend++ = '\t';
            break;
        case 'v':
            *cookend++ = '\v';
            break;
        case 'x':
            switch (*++raw) {
            case '0':
                c = (char)0x00;
                break;
            case '1':
                c = (char)0x10;
                break;
            case '2':
                c = (char)0x20;
                break;
            case '3':
                c = (char)0x30;
                break;
            case '4':
                c = (char)0x40;
                break;
            case '5':
                c = (char)0x50;
                break;
            case '6':
                c = (char)0x60;
                break;
            case '7':
                c = (char)0x70;
                break;
            case '8':
                c = (char)0x80;
                break;
            case '9':
                c = (char)0x90;
                break;
            case 'A':
                FALLTHROUGH
            case 'a':
                c = (char)0xa0;
                break;
            case 'B':
                FALLTHROUGH
            case 'b':
                c = (char)0xb0;
                break;
            case 'C':
                FALLTHROUGH
            case 'c':
                c = (char)0xc0;
                break;
            case 'D':
                FALLTHROUGH
            case 'd':
                c = (char)0xd0;
                break;
            case 'E':
                FALLTHROUGH
            case 'e':
                c = (char)0xe0;
                break;
            case 'F':
                FALLTHROUGH
            case 'f':
                c = (char)0xf0;
                break;
            default:
                return -1;
            }
            switch (*++raw) {
            case '0':
                c += 0x00;
                break;
            case '1':
                c += 0x01;
                break;
            case '2':
                c += 0x02;
                break;
            case '3':
                c += 0x03;
                break;
            case '4':
                c += 0x04;
                break;
            case '5':
                c += 0x05;
                break;
            case '6':
                c += 0x06;
                break;
            case '7':
                c += 0x07;
                break;
            case '8':
                c += 0x08;
                break;
            case '9':
                c += 0x09;
                break;
            case 'A':
                FALLTHROUGH
            case 'a':
                c += 0x0a;
                break;
            case 'B':
                FALLTHROUGH
            case 'b':
                c += 0x0b;
                break;
            case 'C':
                FALLTHROUGH
            case 'c':
                c += 0x0c;
                break;
            case 'D':
                FALLTHROUGH
            case 'd':
                c += 0x0d;
                break;
            case 'E':
                FALLTHROUGH
            case 'e':
                c += 0x0e;
                break;
            case 'F':
                FALLTHROUGH
            case 'f':
                c += 0x0f;
                break;
            default:
                return -2;
            }
            *cookend++ = c;
            break;
        case '\\':
            *cookend++ = '\\';
            break;
        default:
            return -3;
        }
    }
    return (ssize_t)(cookend - cooked);
}

// copy inbuf string to outbuf, replacingg non-printing characters
// slow, but only used for debug output
const char *gps_visibilize(char *outbuf, size_t outlen,
                          const char *inbuf, size_t inlen)
{
    const char *sp;
    size_t next = 0;

    if (NULL == outbuf ||
        0 == outlen ||
        0 == inlen) {
        return "";
    }
    // FIXME!! snprintf() when strlcat() will do!
    for (sp = inbuf; sp < inbuf + inlen && (next + 6) < outlen; sp++) {
        int ret;
        if (ISPRINT(*sp)) {
            ret = snprintf(&outbuf[next], 2, "%c", *sp);
        } else {
            ret = snprintf(&outbuf[next], 6, "\\x%02x",
                           0x00ff & (unsigned)*sp);
        }
        if (1 > ret) {
            // error, or ran out of space
            break;
        }
        next += ret;
    }
    return outbuf;
}


// vim: set expandtab shiftwidth=4
