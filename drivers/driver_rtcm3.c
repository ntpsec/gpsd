/*****************************************************************************
*
*   This is a decoder for RTCM-104 3.x, a serial protocol used for
*   broadcasting pseudorange corrections from differential-GPS reference
*   stations.  The applicable specification is RTCM 10403.1: RTCM Paper
*   177-2006-SC104-STD.  This obsolesces the earlier RTCM-104 2.x
*   specifications. The specification document is proprietary; ordering
*   instructions are accessible from <http://www.rtcm.org/>
*   under "Publications".
*
*   Unike the RTCM 2.x protocol, RTCM3.x does not use the strange
*   sliding-bit-window IS-GPS-200 protocol as a transport layer, but is a
*   self-contained byte-oriented packet protocol.  Packet recognition is
*   handled in the GPSD packet-getter state machine; this code is
*   concerned with unpacking the packets into well-behaved C structures,
*   coping with odd field lengths and fields that may overlap byte
*   boundaries.  These report structures live in gps.h.
*
*   Note that the unpacking this module does is probably useful only for
*   RTCM reporting and diagnostic tools.  It is not necessary when
*   passing RTCM corrections to a GPS, which normally should just be
*   passed an entire correction packet for processing by their internal
*   firmware.
*
*   Decodes of the following types have been verified: 1004, 1005, 1006,
*   1008, 1012, 1013, 1029. There is good reason to believe the 1007 code
*   is correct, as it's identical to 1008 up to where it ends.
*
*   The 1033 decode was arrived at by looking at an rtcminspect dump and noting
*   that it carries an information superset of the 1008.  There are additional
*   Receiver and Firmware fields we're not certain to decode without access
*   to an RTCM3 standard at revision 4 or later, but the guess in the code
*   has been observed to correctly analyze a message with a nonempty Receiver
*   field.
*
*   This file is Copyright 2010 by the GPSD project
*   SPDX-License-Identifier: BSD-2-clause
*
*****************************************************************************/

#include "../include/gpsd_config.h"    // must be before all includes

#include <string.h>

#include "../include/gpsd.h"
#include "../include/bits.h"

// scaling constants for RTCM3 real number types
#define GPS_PSEUDORANGE_RESOLUTION      0.02    // DF011
#define PSEUDORANGE_DIFF_RESOLUTION     0.0005  // DF012, DF042
#define CARRIER_NOISE_RATIO_UNITS       0.25    // DF015, DF045, DF050
#define ANTENNA_POSITION_RESOLUTION     0.0001  // DF025, DF026, DF027
#define GLONASS_PSEUDORANGE_RESOLUTION  0.02    // DF041
#define ANTENNA_DEGREE_RESOLUTION       25e-6   // DF062
#define GPS_EPOCH_TIME_RESOLUTION       0.1     // DF065
// DF069, DF070, DF192, DF193, DF194, DF195
#define PHASE_CORRECTION_RESOLUTION     0.5
// DF156, DF157, DF158, DF166, DF167, DF168, DF169, DF196, DF197
#define TRANSLATION_MM_RESOLUTION       0.001
#define VALIDITY_RESOLUTION             2.0     // DF152, DF153, DF154, DF155
#define SCALE_PPM_RESOLUTION            1e-5    // DF162
#define ROTATION_ARCSEC_RESOLUTION      2e-5    // DF159, DF160, DF161
// DF171, DF172, DF176, DF177, DF178, DF179, DF183, DF184, DF185, DF186
#define PROJ_ORIGIN_RESOLUTION          11e-9
#define DEG_ARCSEC_RESOLUTION           3600
#define CM_RESOLUTION                   0.01    // DF198
#define RES_ARCSEC_RESOLUTION           3e-5    // DF199, DF200

// Other magic values
#define GPS_INVALID_PSEUDORANGE         0x80000 // DF012, DF018
#define GLONASS_INVALID_RANGEINCR       0x2000  // DF047
#define GLONASS_CHANNEL_BASE            7       // DF040

// Large case statements make GNU indent very confused

/* good source on message types:
 * https://software.rtcm-ntrip.org/export/HEAD/ntrip/trunk/BNC/src/bnchelp.html
 * Also look in the BNC source
 * and look at the tklib source: http://www.rtklib.com/
 */

#define ugrab(width)    (bitcount += (width), ubits(buf, \
                                                    bitcount - (width), \
                                                    (width), false))
#define sgrab(width)    (bitcount += (width), sbits(buf,  \
                                                    bitcount - (width), \
                                                    (width), false))

/* copy strings safely.
 * RTCM 3.3 says most strings are 31 chars, or less, of ISO 8859-1
 * but 1007 says DF030 is 20 chars, or less, of ASCII
 * and 1029 DF140 is 255 bytes, or less, of UTF-8
 */
static void rtcm3_copy_string_field(char *dst, size_t dstlen,
                                    const unsigned char *src, size_t srclen)
{
    if (0 == dstlen) {
        return;
    }
    if (srclen >= dstlen) {
        srclen = dstlen - 1;
    }
    (void)memcpy(dst, src, srclen);
    dst[srclen] = '\0';
}

/* decode 1015/1016/1017 header
 * they share a common header
 * TODO: rtklib has C code for these.
 *
 * Return: false if decoded
 *         true if runt
 */
static bool rtcm3_101567(const struct gps_context_t *context,
                         struct rtcm3_t *rtcm, const unsigned char *buf)
{
    int bitcount = 36;    // 8 preamble, 6 zero, 10 length, 12 type

    if (10 > rtcm->length) {
        // need 80 bits, 10 bytes
        GPSD_LOG(LOG_WARN, &context->errout,
                 "RTCM3: rtcm3_101567() type %u runt length %u\n",
                 rtcm->type, rtcm->length);
        rtcm->length = 0;
        return true;
    }

    // 1015, 1016, and 1017 all use the 1015 struct
    rtcm->rtcmtypes.rtcm3_1015.header.network_id = ugrab(12);
    rtcm->rtcmtypes.rtcm3_1015.header.subnetwork_id = ugrab(4);
    rtcm->rtcmtypes.rtcm3_1015.header.tow = ugrab(23);
    rtcm->rtcmtypes.rtcm3_1015.header.multimesg = (bool)ugrab(1);
    rtcm->rtcmtypes.rtcm3_1015.header.master_id = ugrab(12);
    rtcm->rtcmtypes.rtcm3_1015.header.aux_id = ugrab(12);
    rtcm->rtcmtypes.rtcm3_1015.header.satcount = ugrab(4);

    GPSD_LOG(LOG_PROG, &context->errout, "RTCM3: rtcm3_10567(%u) "
             "network_id %u subnetwork_id %u tow %lu multimesg %u "
             "master_id %u aux_id %u satcount %u",
             rtcm->type,
             rtcm->rtcmtypes.rtcm3_1015.header.network_id,
             rtcm->rtcmtypes.rtcm3_1015.header.subnetwork_id,
             rtcm->rtcmtypes.rtcm3_1015.header.tow,
             rtcm->rtcmtypes.rtcm3_1015.header.multimesg,
             rtcm->rtcmtypes.rtcm3_1015.header.master_id,
             rtcm->rtcmtypes.rtcm3_1015.header.aux_id,
             rtcm->rtcmtypes.rtcm3_1015.header.satcount);
    return false;
}

/* decode 4076 header
 * IGS State Space Representation (SSR) Format
 * www.igs.org
 * https://files.igs.org/pub/data/format/igs_ssr_v1.pdf
 *
 * Return: false if decoded
 *         true if runt or undecoded
 */
static bool rtcm3_4076(const struct gps_context_t *context,
                       struct rtcm3_t *rtcm, const unsigned char *buf)
{
    int bitcount = 36;    // 8 preamble, 6 zero, 10 length, 12 type

    if (9 > rtcm->length) {
        // need 72 bits, 9 bytes
        GPSD_LOG(LOG_WARN, &context->errout,
                 "RTCM3: rtcm3_4076() type %u runt length %u\n",
                 rtcm->type, rtcm->length);
        rtcm->length = 0;
        return true;
    }

    rtcm->rtcmtypes.rtcm3_4076.ssr_vers = ugrab(3);
    rtcm->rtcmtypes.rtcm3_4076.igs_num = ugrab(8);
    rtcm->rtcmtypes.rtcm3_4076.ssr_epoch = ugrab(20);
    rtcm->rtcmtypes.rtcm3_4076.ssr_update = ugrab(4);
    rtcm->rtcmtypes.rtcm3_4076.ssr_mmi = ugrab(1);
    rtcm->rtcmtypes.rtcm3_4076.ssr_iod = ugrab(4);
    rtcm->rtcmtypes.rtcm3_4076.ssr_provider = ugrab(16);
    rtcm->rtcmtypes.rtcm3_4076.ssr_solution = ugrab(4);

    GPSD_LOG(LOG_PROG, &context->errout,
             "RTCM3: rtcm3_4076 ver %u igs_num %u Epoch %u update %u mmi %u "
             "IOD %u Provider %u Solution %u\n",
             rtcm->rtcmtypes.rtcm3_4076.ssr_vers,
             rtcm->rtcmtypes.rtcm3_4076.igs_num,
             rtcm->rtcmtypes.rtcm3_4076.ssr_epoch,
             rtcm->rtcmtypes.rtcm3_4076.ssr_update,
             rtcm->rtcmtypes.rtcm3_4076.ssr_mmi,
             rtcm->rtcmtypes.rtcm3_4076.ssr_iod,
             rtcm->rtcmtypes.rtcm3_4076.ssr_provider,
             rtcm->rtcmtypes.rtcm3_4076.ssr_solution);
    return true;
}

/* decode MSM header
 * MSM1 to MSM7 share a common header
 * TODO: rtklib has C code for these.
 *
 * Return: false if decoded
 *         true if runt, or error
 */
static bool rtcm3_decode_msm(const struct gps_context_t *context,
                             struct rtcm3_t *rtcm, const unsigned char *buf)
{
    int bitcount = 36;    // 8 preamble, 6 zero, 10 length, 12 type
    unsigned n_sig = 0, n_sat = 0, n_cell = 0, n_active = 0;
    unsigned sat_bits = 0, sig_bits = 0, need_bytes;
    uint64_t sat_mask, cell_mask;
    uint32_t sig_mask;
    unsigned i;

    if (22 > rtcm->length) {
        // need 169 bits, 21.125 bytes
        GPSD_LOG(LOG_WARN, &context->errout,
                 "RTCM3: rtcm3_decode_msm() type %u runt length %u\n",
                 rtcm->type, rtcm->length);
        rtcm->length = 0;    // set to zero to prevent JSON decode
        return true;
    }

    rtcm->rtcmtypes.rtcm3_msm.station_id = ugrab(12);
    rtcm->rtcmtypes.rtcm3_msm.tow = ugrab(30);
    rtcm->rtcmtypes.rtcm3_msm.sync = ugrab(1);
    rtcm->rtcmtypes.rtcm3_msm.IODS = ugrab(3);
    bitcount += 7;    // skip 7 reserved bits, DF001
    rtcm->rtcmtypes.rtcm3_msm.steering = ugrab(2);
    rtcm->rtcmtypes.rtcm3_msm.ext_clk = ugrab(2);
    rtcm->rtcmtypes.rtcm3_msm.smoothing = ugrab(1);
    rtcm->rtcmtypes.rtcm3_msm.interval = ugrab(3);
    // FIXME: rtcm->rtcmtypes.rtcm3_msm.sat_mask = ugrab(64);
    // ugrab(56) is max, can't do 64, so stack it
    rtcm->rtcmtypes.rtcm3_msm.sat_mask = ugrab(32) << 32;
    rtcm->rtcmtypes.rtcm3_msm.sat_mask |= ugrab(32);
    rtcm->rtcmtypes.rtcm3_msm.sig_mask = ugrab(32);

    // count satellites
    sat_mask = rtcm->rtcmtypes.rtcm3_msm.sat_mask;
    while (sat_mask) {
        n_sat += sat_mask & 1;
        sat_mask >>= 1;
    }
    // count signals
    sig_mask = rtcm->rtcmtypes.rtcm3_msm.sig_mask;
    while (sig_mask) {
        n_sig += sig_mask & 1;
        sig_mask >>= 1;
    }
    // determine cells
    n_cell = n_sat * n_sig;

    if (0 == n_sat ||
        0 == n_sig ||
        RTCM3_MAX_SATELLITES < n_sat ||
        RTCM3_MAX_SATELLITES < n_cell) {
        GPSD_LOG(LOG_WARN, &context->errout,
                 "RTCM3: rtcm3_decode_msm(%u) interval %u  sat_mask x%llx "
                 "sig_mask x%x invalid n_cell %u\n",
                 rtcm->type,
                 rtcm->rtcmtypes.rtcm3_msm.interval,
                 (unsigned long long)rtcm->rtcmtypes.rtcm3_msm.sat_mask,
                 rtcm->rtcmtypes.rtcm3_msm.sig_mask,
                 n_cell);
        rtcm->length = 0;    // set to zero to prevent JSON decode
        return true;
    }
    rtcm->rtcmtypes.rtcm3_msm.n_sat = n_sat;
    rtcm->rtcmtypes.rtcm3_msm.n_sig = n_sig;
    rtcm->rtcmtypes.rtcm3_msm.n_cell = n_cell;

    need_bytes = BITS_TO_BYTES(169 + n_cell);
    if (need_bytes > rtcm->length) {
        GPSD_LOG(LOG_WARN, &context->errout,
                 "RTCM3: rtcm3_decode_msm(%u) runt cell_mask length %u "
                 "need %u\n",
                 rtcm->type, rtcm->length, need_bytes);
        rtcm->length = 0;
        return true;
    }

    // cell_mask is variable length!  ugrab() width max is 56
    if (56 >= n_cell) {
        rtcm->rtcmtypes.rtcm3_msm.cell_mask = ugrab(n_cell);
    } else {
        // 57 to 64, breaks ugrab(), workaround it...
        rtcm->rtcmtypes.rtcm3_msm.cell_mask = ugrab(56);
        rtcm->rtcmtypes.rtcm3_msm.cell_mask <<= n_cell - 56;
        rtcm->rtcmtypes.rtcm3_msm.cell_mask |= ugrab(n_cell - 56);
    }

    // count active cells present in signal data section
    cell_mask = rtcm->rtcmtypes.rtcm3_msm.cell_mask;
    while (cell_mask) {
        n_active += cell_mask & 1;
        cell_mask >>= 1;
    }

    switch (rtcm->rtcmtypes.rtcm3_msm.msm) {
    case 1:
        sat_bits = 10;
        sig_bits = 15;
        break;
    case 2:
        sat_bits = 10;
        sig_bits = 27;
        break;
    case 3:
        sat_bits = 10;
        sig_bits = 42;
        break;
    case 4:
        sat_bits = 18;
        sig_bits = 48;
        break;
    case 5:
        sat_bits = 36;
        sig_bits = 63;
        break;
    case 6:
        sat_bits = 18;
        sig_bits = 65;
        break;
    case 7:
        sat_bits = 36;
        sig_bits = 80;
        break;
    default:
        rtcm->length = 0;
        return true;
    }

    need_bytes = BITS_TO_BYTES(169 + n_cell + (n_sat * sat_bits) +
                               (n_active * sig_bits));
    if (need_bytes > rtcm->length) {
        GPSD_LOG(LOG_WARN, &context->errout,
                 "RTCM3: rtcm3_decode_msm(%u) runt payload length %u "
                 "need %u (n_sat %u n_active %u)\n",
                 rtcm->type, rtcm->length, need_bytes, n_sat, n_active);
        rtcm->length = 0;
        return true;
    }

    // Decode Satellite Data

    // Decode DF397 (MSM 4-7)
    if (4 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        5 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        6 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        7 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_msm.n_sat; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sat[i].rr_ms = ugrab(8);
        }
    }

    // Decode Extended Info (MSM 5+7)
    if (5 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        7 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_msm.n_sat; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sat[i].ext_info = ugrab(4);
        }
    }

    // Decode DF398 (MSM 1-7)
    for (i = 0; i < rtcm->rtcmtypes.rtcm3_msm.n_sat; i++) {
        rtcm->rtcmtypes.rtcm3_msm.sat[i].rr_m1 = ugrab(10);
    }
    ;

    // Decode DF399 (MSM 5+7)
    if (5 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        7 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_msm.n_sat; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sat[i].rates_rphr = ugrab(14);
        }
    }

    // Decode Signal Data

    // Decode DF400 (MSM 1,3,4,5) resp. DF405 (MSM 6+7)
    if (1 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        3 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        4 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        5 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < n_active; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sig[i].pseudo_r = sgrab(15);
        }
    } else if (6 == rtcm->rtcmtypes.rtcm3_msm.msm ||
               7 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < n_active; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sig[i].pseudo_r = sgrab(20);
        }
    }

    // Decode DF401 (MSM 2,3,4,5) resp. DF406 (MSM 6+7)
    if (2 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        3 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        4 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        5 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < n_active; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sig[i].phase_r = sgrab(22);
        }
    } else if (6 == rtcm->rtcmtypes.rtcm3_msm.msm ||
               7 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < n_active; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sig[i].phase_r = sgrab(24);
        }
    }

    // Decode DF402 (MSM 2,3,4,5) resp. DF407 (MSM 6+7)
    if (2 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        3 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        4 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        5 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < n_active; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sig[i].lti = ugrab(4);
        }
    } else if (6 == rtcm->rtcmtypes.rtcm3_msm.msm ||
               7 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < n_active; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sig[i].lti = ugrab(10);
        }
    }

    // Decode DF420 (MSM 2-7)
    if (2 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        3 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        4 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        5 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        6 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        7 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < n_active; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sig[i].half_amb = ugrab(1);
        }
    }

    // Decode DF403 (MSM 4+5) resp. DF408 (MSM 6+7)
    if (4 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        5 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < n_active; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sig[i].cnr = ugrab(6);
        }
    } else if (6 == rtcm->rtcmtypes.rtcm3_msm.msm ||
               7 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < n_active; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sig[i].cnr = ugrab(10);
        }
    }

    // Decode DF404 (MSM 5+7)
    if (5 == rtcm->rtcmtypes.rtcm3_msm.msm ||
        7 == rtcm->rtcmtypes.rtcm3_msm.msm) {
        for (i = 0; i < n_active; i++) {
            rtcm->rtcmtypes.rtcm3_msm.sig[i].cnr = sgrab(15);
        }
    }

    // tow is %llu for 32-bit compatibility
    GPSD_LOG(LOG_PROG, &context->errout, "RTCM3: rtcm3_decode_msm(%u) "
             "gnssid %u MSM%u id %u tow %llu sync %u IODS %u "
             "steering %u ext_clk %u smoothing %u interval %u "
             "sat_mask x%llx sig_mask x%lx cell_mask %llx\n",
             rtcm->type,
             rtcm->rtcmtypes.rtcm3_msm.gnssid,
             rtcm->rtcmtypes.rtcm3_msm.msm,
             rtcm->rtcmtypes.rtcm3_msm.station_id,
             (unsigned long long)rtcm->rtcmtypes.rtcm3_msm.tow,
             rtcm->rtcmtypes.rtcm3_msm.sync,
             rtcm->rtcmtypes.rtcm3_msm.IODS,
             rtcm->rtcmtypes.rtcm3_msm.steering,
             rtcm->rtcmtypes.rtcm3_msm.ext_clk,
             rtcm->rtcmtypes.rtcm3_msm.smoothing,
             rtcm->rtcmtypes.rtcm3_msm.interval,
             (long long unsigned)rtcm->rtcmtypes.rtcm3_msm.sat_mask,
             (long unsigned)rtcm->rtcmtypes.rtcm3_msm.sig_mask,
             (long long unsigned)rtcm->rtcmtypes.rtcm3_msm.cell_mask);
    return false;
}

/* break out the raw bits into the scaled report-structure fields
 *
 * Return: void
 */
void rtcm3_unpack(const struct gps_context_t *context,
                  struct rtcm3_t *rtcm, const unsigned char *buf)
{
    unsigned n = 0, n2, n3, n4;
    int bitcount = 0;
    unsigned i;
    long temp;
    bool unknown = true;              // we don't know how to decode
    const char *msg_name = "Unknown"; // we know the name
    unsigned preamble, mbz;           // preamble 0xd3, and must be zero
    unsigned bad_len = 0;

#define GPS_PSEUDORANGE(fld, len) \
        temp = ugrab(len);                          \
        if (temp == GPS_INVALID_PSEUDORANGE) {      \
            fld.pseudorange = 0;                    \
        } else {                                    \
            fld.pseudorange = temp * GPS_PSEUDORANGE_RESOLUTION; \
        }

#define RANGEDIFF(fld, len) \
        temp = (long)sgrab(len);                    \
        if (temp == GPS_INVALID_PSEUDORANGE) {      \
            fld.rangediff = 0;                      \
        } else {                                    \
            fld.rangediff = temp * PSEUDORANGE_DIFF_RESOLUTION; \
        }

    memset(rtcm, 0, sizeof(struct rtcm3_t));

// check preamble and zero bits
    preamble = ugrab(8);
    mbz = ugrab(6);
    if (0xD3 != preamble ||
        0 != mbz) {
        // The mbz may eventually used for RTCM version.
        GPSD_LOG(LOG_WARN, &context->errout,
                 "RTCM3: invalid preamble x%2x or mbz x%x\n",
                 preamble, mbz);
        return;
    }

    rtcm->length = ugrab(10);
    if (2 > rtcm->length) {
        // ignore zero payload messages, they do not evan have type
        // need 2 bytes just to read 10 bit type.
        GPSD_LOG(LOG_PROG, &context->errout,
                 "RTCM3: bad payload length %u bitcount %d\n",
                 rtcm->length, bitcount);
        return;
    }
    rtcm->type = ugrab(12);

    GPSD_LOG(LOG_IO, &context->errout,
             "RTCM3: type %d payload length %u bitcount %d\n",
             rtcm->type, rtcm->length, bitcount);

// RTCM3 message type numbers start at 1001
    switch (rtcm->type) {
    case 1001:
        msg_name = "GPS Basic RTK, L1 Only";
        if (8 > rtcm->length) {
            bad_len = 8;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1001.header.station_id = ugrab(12);
        rtcm->rtcmtypes.rtcm3_1001.header.tow = ugrab(30);
        rtcm->rtcmtypes.rtcm3_1001.header.sync = (bool)ugrab(1);
        n = ugrab(5);
        if (BITS_TO_BYTES(64 + (58 * n)) > rtcm->length) {
            // exact: ceil(8 + 7.25 * n)
            bad_len = BITS_TO_BYTES(64 + (58 * n));
            break;
        }
        rtcm->rtcmtypes.rtcm3_1001.header.satcount = n;
        rtcm->rtcmtypes.rtcm3_1001.header.smoothing = (bool)ugrab(1);
        rtcm->rtcmtypes.rtcm3_1001.header.interval = ugrab(3);
#define R1001 rtcm->rtcmtypes.rtcm3_1001.rtk_data[i]
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_1001.header.satcount; i++) {
            R1001.ident = ugrab(6);
            R1001.L1.indicator = ugrab(1);
            GPS_PSEUDORANGE(R1001.L1, 24);
            RANGEDIFF(R1001.L1, 20);
            R1001.L1.locktime = ugrab(7);
        }
#undef R1001
        unknown = false;
        break;

    case 1002:
        msg_name = "GPS Extended RTK, L1 Only";
        if (8 > rtcm->length) {
            bad_len = 8;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1002.header.station_id = ugrab(12);
        rtcm->rtcmtypes.rtcm3_1002.header.tow = ugrab(30);
        rtcm->rtcmtypes.rtcm3_1002.header.sync = (bool)ugrab(1);
        n = ugrab(5);
        if (BITS_TO_BYTES(64 + (74 * n)) > rtcm->length) {
            // exact: ceil(8 + 9.25 * n)
            bad_len = BITS_TO_BYTES(64 + (74 * n));
            break;
        }
        rtcm->rtcmtypes.rtcm3_1002.header.satcount = n;
        rtcm->rtcmtypes.rtcm3_1002.header.smoothing = (bool)ugrab(1);
        rtcm->rtcmtypes.rtcm3_1002.header.interval = ugrab(3);
#define R1002 rtcm->rtcmtypes.rtcm3_1002.rtk_data[i]
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_1002.header.satcount; i++) {
            R1002.ident = ugrab(6);
            R1002.L1.indicator = ugrab(1);
            GPS_PSEUDORANGE(R1002.L1, 24);
            RANGEDIFF(R1002.L1, 20);
            R1002.L1.locktime = ugrab(7);
            R1002.L1.ambiguity = ugrab(8);
            R1002.L1.CNR = (ugrab(8)) * CARRIER_NOISE_RATIO_UNITS;
        }
#undef R1002
        unknown = false;
        break;

    case 1003:
        msg_name = "GPS Basic RTK, L1 & L2";
        if (8 > rtcm->length) {
            bad_len = 8;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1003.header.station_id = ugrab(12);
        rtcm->rtcmtypes.rtcm3_1003.header.tow = ugrab(30);
        rtcm->rtcmtypes.rtcm3_1003.header.sync = (bool)ugrab(1);
        n = ugrab(5);
        if (BITS_TO_BYTES(64 + (101 * n)) > rtcm->length) {
            // exact: ceil(8 + 12.625 * n)
            bad_len = BITS_TO_BYTES(64 + (101 * n));
            break;
        }
        rtcm->rtcmtypes.rtcm3_1003.header.satcount = n;
        rtcm->rtcmtypes.rtcm3_1003.header.smoothing = (bool)ugrab(1);
        rtcm->rtcmtypes.rtcm3_1003.header.interval = ugrab(3);
#define R1003 rtcm->rtcmtypes.rtcm3_1003.rtk_data[i]
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_1003.header.satcount; i++) {
            R1003.ident = ugrab(6);
            R1003.L1.indicator = ugrab(1);
            GPS_PSEUDORANGE(R1003.L1, 24);
            RANGEDIFF(R1003.L1, 20);
            R1003.L1.locktime = ugrab(7);
            R1003.L2.indicator = ugrab(2);
            // DF017, L2-L1 Pseudorange Difference, 14 bits
            GPS_PSEUDORANGE(R1003.L2, 14);
            temp = (long)sgrab(20);
            if (temp == GPS_INVALID_PSEUDORANGE) {
                R1003.L2.rangediff = 0;
            } else {
                R1003.L2.rangediff = temp * PSEUDORANGE_DIFF_RESOLUTION;
            }
            R1003.L2.locktime = ugrab(7);
        }
#undef R1003
        unknown = false;
        break;

    case 1004:
        msg_name = "GPS Extended RTK, L1 & L2";
        if (8 > rtcm->length) {
            bad_len = 8;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1004.header.station_id = ugrab(12);
        rtcm->rtcmtypes.rtcm3_1004.header.tow = ugrab(30);
        rtcm->rtcmtypes.rtcm3_1004.header.sync = (bool)ugrab(1);
        n = ugrab(5);
        bad_len = ceil(8.0 + (15.625 * n));
        if (bad_len != rtcm->length) {
            // exactly: 8 + (15.625 * n)
            break;
        }
        bad_len = 0;
        rtcm->rtcmtypes.rtcm3_1004.header.satcount = n;
        rtcm->rtcmtypes.rtcm3_1004.header.smoothing = (bool)ugrab(1);
        rtcm->rtcmtypes.rtcm3_1004.header.interval = ugrab(3);
#define R1004 rtcm->rtcmtypes.rtcm3_1004.rtk_data[i]
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_1004.header.satcount; i++) {
            R1004.ident = ugrab(6);
            R1004.L1.indicator = (bool)ugrab(1);
            GPS_PSEUDORANGE(R1004.L1, 24);
            RANGEDIFF(R1004.L1, 20);
            R1004.L1.locktime = ugrab(7);
            R1004.L1.ambiguity = ugrab(8);
            R1004.L1.CNR = ugrab(8) * CARRIER_NOISE_RATIO_UNITS;
            R1004.L2.indicator = ugrab(2);
            GPS_PSEUDORANGE(R1004.L2, 14);
            RANGEDIFF(R1004.L2, 20);
            R1004.L2.locktime = ugrab(7);
            R1004.L2.CNR = ugrab(8) * CARRIER_NOISE_RATIO_UNITS;
        }
#undef R1004
        unknown = false;
        break;

    case 1005:
        msg_name = "Stationary Antenna Reference Point, No Height Information";
        // 19 bytes
        if (19 != rtcm->length) {
            bad_len = 19;
            break;
        }
#define R1005 rtcm->rtcmtypes.rtcm3_1005
        R1005.station_id = ugrab(12);
        ugrab(6);    // reserved
        R1005.system = ugrab(3);
        R1005.reference_station = (bool)ugrab(1);
        R1005.ecef_x = sgrab(38) * ANTENNA_POSITION_RESOLUTION;
        R1005.single_receiver = ugrab(1);
        ugrab(1);
        R1005.ecef_y = sgrab(38) * ANTENNA_POSITION_RESOLUTION;
        ugrab(2);
        R1005.ecef_z = sgrab(38) * ANTENNA_POSITION_RESOLUTION;
#undef R1005
        unknown = false;
        break;

    case 1006:
        msg_name = "Stationary Antenna Reference Point, w/ Height Info";
        // 21 bytes
        if (21 != rtcm->length) {
            bad_len = 21;
            break;
        }
#define R1006 rtcm->rtcmtypes.rtcm3_1006
        R1006.station_id = ugrab(12);
        (void)ugrab(6);    // reserved
        R1006.system = ugrab(3);
        R1006.reference_station = (bool)ugrab(1);
        R1006.ecef_x = sgrab(38) * ANTENNA_POSITION_RESOLUTION;
        R1006.single_receiver = ugrab(1);
        ugrab(1);
        R1006.ecef_y = sgrab(38) * ANTENNA_POSITION_RESOLUTION;
        ugrab(2);
        R1006.ecef_z = sgrab(38) * ANTENNA_POSITION_RESOLUTION;
        R1006.height = ugrab(16) * ANTENNA_POSITION_RESOLUTION;
#undef R1006
        unknown = false;
        break;

    case 1007:
        msg_name = "Antenna Description";
        // 5 to 36 bytes
        if (5 > rtcm->length) {
            bad_len = 5;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1007.station_id = ugrab(12);
        n = ugrab(8);
        if ((5 + n) != rtcm->length) {
            bad_len = 5 + n;
            break;
        }
        // 1007 says DF030 is 20 chars, or less, of ASCII
        rtcm3_copy_string_field(rtcm->rtcmtypes.rtcm3_1007.descriptor,
                                sizeof(rtcm->rtcmtypes.rtcm3_1007.descriptor),
                                buf + 7, n);
        bitcount += 8 * n;
        rtcm->rtcmtypes.rtcm3_1007.setup_id = ugrab(8);
        unknown = false;
        break;

    case 1008:
        msg_name = "Antenna Description & Serial Number";
        // 6 to 68 bytes
        if (6 > rtcm->length) {
            bad_len = 6;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1008.station_id = ugrab(12);
        n = ugrab(8);
        if ((6 + n) > rtcm->length) {
            bad_len = 6 + n;
            break;
        }
        rtcm3_copy_string_field(rtcm->rtcmtypes.rtcm3_1008.descriptor,
                                sizeof(rtcm->rtcmtypes.rtcm3_1008.descriptor),
                                buf + 7, n);
        bitcount += 8 * n;
        rtcm->rtcmtypes.rtcm3_1008.setup_id = ugrab(8);
        n2 = ugrab(8);
        if ((6 + n + n2) != rtcm->length) {
            bad_len = 6 + n + n2;
            break;
        }
        rtcm3_copy_string_field(rtcm->rtcmtypes.rtcm3_1008.serial,
                                sizeof(rtcm->rtcmtypes.rtcm3_1008.serial),
                                buf + 9 + n, n2);
        // bitcount += 8 * n2;
        unknown = false;
        break;

    case 1009:
        msg_name = "GLONASS Basic RTK, L1 Only";
        if (8 > rtcm->length) {
            bad_len = 8;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1009.header.station_id = ugrab(12);
        rtcm->rtcmtypes.rtcm3_1009.header.tow = ugrab(27);
        rtcm->rtcmtypes.rtcm3_1009.header.sync = (bool)ugrab(1);
        n = ugrab(5);
        if (BITS_TO_BYTES(61 + (64 * n)) > rtcm->length) {
            // exact: ceil(7.625 + 8 * n)
            bad_len = BITS_TO_BYTES(61 + (64 * n));
            break;
        }
        rtcm->rtcmtypes.rtcm3_1009.header.satcount = n;
        rtcm->rtcmtypes.rtcm3_1009.header.smoothing = (bool)ugrab(1);
        rtcm->rtcmtypes.rtcm3_1009.header.interval = ugrab(3);
#define R1009 rtcm->rtcmtypes.rtcm3_1009.rtk_data[i]
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_1009.header.satcount; i++) {
            R1009.ident = ugrab(6);
            R1009.L1.indicator = (bool)ugrab(1);
            R1009.L1.channel = (short)ugrab(5) - GLONASS_CHANNEL_BASE;
            R1009.L1.pseudorange = ugrab(25) * GLONASS_PSEUDORANGE_RESOLUTION;
            RANGEDIFF(R1009.L1, 20);
            R1009.L1.locktime = ugrab(7);
        }
#undef R1009
        unknown = false;
        break;

    case 1010:
        msg_name = "GLONASS Extended RTK, L1 Only";
        if (8 > rtcm->length) {
            bad_len = 8;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1010.header.station_id =
            (unsigned short)ugrab(12);
        rtcm->rtcmtypes.rtcm3_1010.header.tow = ugrab(27);
        rtcm->rtcmtypes.rtcm3_1010.header.sync = (bool)ugrab(1);
        n = ugrab(5);
        bad_len = ceil(7.625 + (9.875 * n));
        if (bad_len != rtcm->length) {
            // exactly: 7.625 + (9.875 * n)
            break;
        }
        bad_len = 0;
        rtcm->rtcmtypes.rtcm3_1010.header.satcount = n;
        rtcm->rtcmtypes.rtcm3_1010.header.smoothing = (bool)ugrab(1);
        rtcm->rtcmtypes.rtcm3_1010.header.interval = ugrab(3);
#define R1010 rtcm->rtcmtypes.rtcm3_1010.rtk_data[i]
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_1010.header.satcount; i++) {
            R1010.ident = ugrab(6);
            R1010.L1.indicator = (bool)ugrab(1);
            R1010.L1.channel = (short)ugrab(5) - GLONASS_CHANNEL_BASE;
            R1010.L1.pseudorange = ugrab(25) * GLONASS_PSEUDORANGE_RESOLUTION;
            RANGEDIFF(R1010.L1, 20);
            R1010.L1.locktime = ugrab(7);
            R1010.L1.ambiguity = ugrab(7);
            R1010.L1.CNR = ugrab(8) * CARRIER_NOISE_RATIO_UNITS;
        }
#undef R1010
        unknown = false;
        break;

    case 1011:
        msg_name = "GLONASS Basic RTK, L1 & L2";
        if (8 > rtcm->length) {
            bad_len = 8;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1011.header.station_id =
            (unsigned short)ugrab(12);
        rtcm->rtcmtypes.rtcm3_1011.header.tow = ugrab(27);
        rtcm->rtcmtypes.rtcm3_1011.header.sync = (bool)ugrab(1);
        n = ugrab(5);
        bad_len = ceil(7.625 + (13.375 * n));
        if (bad_len != rtcm->length) {
            // exactly: 7.625 + (13.375 * n)
            break;
        }
        bad_len = 0;
        rtcm->rtcmtypes.rtcm3_1011.header.satcount = n;
        rtcm->rtcmtypes.rtcm3_1011.header.smoothing = (bool)ugrab(1);
        rtcm->rtcmtypes.rtcm3_1011.header.interval = ugrab(3);
#define R1011 rtcm->rtcmtypes.rtcm3_1011.rtk_data[i]
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_1011.header.satcount; i++) {
            unsigned rangeincr;

            R1011.ident = ugrab(6);
            R1011.L1.indicator = (bool)ugrab(1);
            R1011.L1.channel = (short)ugrab(5) - GLONASS_CHANNEL_BASE;
            R1011.L1.pseudorange = ugrab(25) * GLONASS_PSEUDORANGE_RESOLUTION;
            RANGEDIFF(R1011.L1, 20);
            R1011.L1.locktime = ugrab(7);
            /* Same as 1012, without the ambiguity and CNR fields:
             * DF046 (2), DF047 (14), DF048 (20), DF049 (7) */
            R1011.L2.indicator = ugrab(2);
            rangeincr = ugrab(14);
            if (GLONASS_INVALID_RANGEINCR == rangeincr) {
                R1011.L2.pseudorange = NAN;
            } else {
                R1011.L2.pseudorange = rangeincr *
                                       GLONASS_PSEUDORANGE_RESOLUTION;
            }
            RANGEDIFF(R1011.L2, 20);
            R1011.L2.locktime = ugrab(7);
        }
#undef R1011
        unknown = false;
        break;

    case 1012:
        msg_name = "GLONASS Extended RTK, L1 & L2";
        if (8 > rtcm->length) {
            bad_len = 8;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1012.header.station_id = ugrab(12);
        rtcm->rtcmtypes.rtcm3_1012.header.tow = ugrab(27);
        rtcm->rtcmtypes.rtcm3_1012.header.sync = (bool)ugrab(1);
        n = ugrab(5);
        bad_len = ceil(7.625 + (16.25 * n));
        if (bad_len != rtcm->length) {
            // exactly: 7.625 + (16.25 * n)
            break;
        }
        bad_len = 0;
        rtcm->rtcmtypes.rtcm3_1012.header.satcount = n;
        rtcm->rtcmtypes.rtcm3_1012.header.smoothing = (bool)ugrab(1);
        rtcm->rtcmtypes.rtcm3_1012.header.interval = ugrab(3);
#define R1012 rtcm->rtcmtypes.rtcm3_1012.rtk_data[i]
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_1012.header.satcount; i++) {
            unsigned rangeincr;

            R1012.ident = ugrab(6);
            R1012.L1.indicator = (bool)ugrab(1);
            R1012.L1.channel = (short)ugrab(5) - GLONASS_CHANNEL_BASE;
            R1012.L1.pseudorange = ugrab(25) * GLONASS_PSEUDORANGE_RESOLUTION;
            RANGEDIFF(R1012.L1, 20);
            R1012.L1.locktime = ugrab(7);
            R1012.L1.ambiguity = ugrab(7);
            R1012.L1.CNR = ugrab(8) * CARRIER_NOISE_RATIO_UNITS;
            R1012.L2.indicator = (bool)ugrab(2);
            rangeincr = ugrab(14);
            if (rangeincr == GLONASS_INVALID_RANGEINCR) {
                R1012.L2.pseudorange = 0;
            } else {
                R1012.L2.pseudorange = (rangeincr *
                                        GLONASS_PSEUDORANGE_RESOLUTION);
            }
            RANGEDIFF(R1012.L2, 20);
            R1012.L2.locktime = ugrab(7);
            R1012.L2.CNR = ugrab(8) * CARRIER_NOISE_RATIO_UNITS;
        }
#undef R1012
        unknown = false;
        break;

    case 1013:
        msg_name = "System Parameters";
        if (9 > rtcm->length) {
            bad_len = 9;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1013.station_id = ugrab(12);
        rtcm->rtcmtypes.rtcm3_1013.mjd = ugrab(16);
        rtcm->rtcmtypes.rtcm3_1013.sod = ugrab(17);
        n = ugrab(5);
        bad_len = ceil(8.75 + (3.625 * n));
        if (bad_len != rtcm->length) {
            // exactly: 8.75 + (3.625 * n)
            break;
        }
        bad_len = 0;
        rtcm->rtcmtypes.rtcm3_1013.ncount = n;
        rtcm->rtcmtypes.rtcm3_1013.leapsecs = ugrab(8);
#define R1013 rtcm->rtcmtypes.rtcm3_1013.announcements[i]
        for (i = 0; i < rtcm->rtcmtypes.rtcm3_1013.ncount; i++) {
            R1013.id = ugrab(12);
            R1013.sync = (bool)ugrab(1);
            R1013.interval = ugrab(16);
        }
#undef R1013
        unknown = false;
        break;

    case 1014:
        msg_name = "Network Auxiliary Station Data";
        // coordinate difference between one Aux station and master station
        if (15 != rtcm->length) {
            bad_len = 15;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1014.network_id = (int)ugrab(8);
        rtcm->rtcmtypes.rtcm3_1014.subnetwork_id = (int)ugrab(4);
        rtcm->rtcmtypes.rtcm3_1014.stationcount = (char)ugrab(5);
        rtcm->rtcmtypes.rtcm3_1014.master_id = (int)ugrab(12);
        rtcm->rtcmtypes.rtcm3_1014.aux_id = (int)ugrab(12);
        rtcm->rtcmtypes.rtcm3_1014.d_lat =
            ugrab(20) * ANTENNA_DEGREE_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1014.d_lon =
            ugrab(21) * ANTENNA_DEGREE_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1014.d_alt = ugrab(23) / 1000;
        unknown = false;
        break;

    case 1015:
        /* RTCM 3.1
         * GPS Ionospheric Correction Differences for all satellites
         * between the master station and one auxiliary station
         * 10 bytes minimum (80 bits)
         */
        if (10 > rtcm->length) {
            // need 80 bits, 10 bytes
            bad_len = 10;
            break;
        }

        unknown = rtcm3_101567(context, rtcm, buf);
        msg_name = "GPS Ionospheric Correction Differences";
        break;

    case 1016:
        /* RTCM 3.1
         * GPS Geometric Correction Differences for all satellites between
         * the master station and one auxiliary station.
         * 10 bytes minimum (80 bits)
         */
        if (10 > rtcm->length) {
            // need 80 bits, 10 bytes
            bad_len = 10;
            break;
        }
        unknown = rtcm3_101567(context, rtcm, buf);
        msg_name = "GPS Geometric Correction Differences";
        break;

    case 1017:
        /* RTCM 3.1
         * GPS Combined Geometric and Ionospheric Correction Differences
         * for all satellites between one Aux station and the master station
         * (same content as both types 1015 and 1016 together, but less size)
         * 10 bytes minimum (80 bits)
         */
        if (10 > rtcm->length) {
            // need 80 bits, 10 bytes
            bad_len = 10;
            break;
        }
        unknown = rtcm3_101567(context, rtcm, buf);
        msg_name = "GPS Combined Geometric and Ionospheric "
                   "Correction Differences";
        break;

    case 1018:
        /* RTCM 3.1
         * Reserved for alternative Ionospheric Correction Difference Message
         */
        msg_name = "Reserved for alternative Ionospheric Correction "
                   "Differences";
        break;

    case 1019:
        /* RTCM 3.1 - 1020
         * GPS Ephemeris
         * 62 bytes
         */
        if (61 != rtcm->length) {
            bad_len = 61;
            break;
        }
        // TODO: rtklib has C code for this one.
        msg_name = "GPS Ephemeris";
        break;

    case 1020:
        /* RTCM 3.1 - 1020
         * GLONASS Ephemeris
         * 45 bytes
         */
        if (45 != rtcm->length) {
            bad_len = 45;
            break;
        }
        // TODO: rtklib has C code for this one.
        msg_name = "GLO Ephemeris";
        break;

    case 1021:
        /* RTCM 3.1
         * Helmert / Abridged Molodenski Transformation parameters
         */
        msg_name = "Helmert / Abridged Molodenski Transformation "
                   "parameters";
        if (52 > rtcm->length) {
            // exact: ceil(51.5 + n + n2) = 52 + n + n2
            bad_len = 52;
            break;
        }
        // Set Source-Name
        n = ugrab(5);
        if ((sizeof(rtcm->rtcmtypes.rtcm3_1021.src_name) - 1) <= n) {
            // paranoia
            n = sizeof(rtcm->rtcmtypes.rtcm3_1021.src_name) - 1;
        }
        if ((52 + n) > rtcm->length) {
            bad_len = 52 + n;
            break;
        }
        for (i = 0; i < n; i++) {
            // Grrr.  Not byte aligned
            rtcm->rtcmtypes.rtcm3_1021.src_name[i] = (char)ugrab(8);
        }
        rtcm->rtcmtypes.rtcm3_1021.src_name[n] = '\0';
        // Set Target-Name
        n2 = (unsigned)ugrab(5);
        if ((sizeof(rtcm->rtcmtypes.rtcm3_1021.tar_name) - 1) <= n2) {
            // paranoia
            n2 = sizeof(rtcm->rtcmtypes.rtcm3_1021.tar_name) - 1;
        }
        if ((52 + n + n2) > rtcm->length) {
            bad_len = 52 + n + n2;
            break;
        }
        for (i = 0; i < n2; i++) {
            rtcm->rtcmtypes.rtcm3_1021.tar_name[i] = (char)ugrab(8);
        }
        rtcm->rtcmtypes.rtcm3_1021.tar_name[n2] = '\0';
        rtcm->rtcmtypes.rtcm3_1021.sys_id_num = ugrab(8);
#define R1021 rtcm->rtcmtypes.rtcm3_1021.ut_tr_msg_id[i]
        for (i = 0; i < RTCM3_DF148_SIZE; i++) {
            R1021 = (bool)ugrab(1);
        }
#undef R1021
        rtcm->rtcmtypes.rtcm3_1021.plate_number = ugrab(5);
        rtcm->rtcmtypes.rtcm3_1021.computation_id = ugrab(4);
        rtcm->rtcmtypes.rtcm3_1021.height_id = ugrab(2);
        rtcm->rtcmtypes.rtcm3_1021.lat_origin = sgrab(19) *
                                                VALIDITY_RESOLUTION /
                                                DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.lon_origin = sgrab(20) *
                                                VALIDITY_RESOLUTION /
                                                DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.lat_extension = sgrab(14) *
                                                   VALIDITY_RESOLUTION /
                                                   DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.lon_extension = sgrab(14) *
                                                   VALIDITY_RESOLUTION /
                                                   DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.x_trans = sgrab(23) *
                                             TRANSLATION_MM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.y_trans = sgrab(23) *
                                             TRANSLATION_MM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.z_trans = sgrab(23) *
                                             TRANSLATION_MM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.x_rot = sgrab(32) *
                                           ROTATION_ARCSEC_RESOLUTION /
                                           DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.y_rot = sgrab(32) *
                                           ROTATION_ARCSEC_RESOLUTION /
                                           DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.z_rot = sgrab(32) *
                                           ROTATION_ARCSEC_RESOLUTION /
                                           DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.ds = sgrab(25) * SCALE_PPM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.add_as = sgrab(24) *
                                            TRANSLATION_MM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.add_bs = sgrab(25) *
                                            TRANSLATION_MM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.add_at = sgrab(24) *
                                            TRANSLATION_MM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.add_bt = sgrab(25) *
                                            TRANSLATION_MM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1021.quality_hori = ugrab(3);
        rtcm->rtcmtypes.rtcm3_1021.quality_vert = ugrab(3);

        unknown = false;
        break;

    case 1022:
        /* RTCM 3.1
         * Molodenski-Badekas transformation parameters
         */
        msg_name = "Molodenski-Badekas transformation parameters";
        if (64 > rtcm->length) {
            // actually 64,625 + n + m
            bad_len = 64;
            break;
        }
        break;

    case 1023:
        /* RTCM 3.1
         * Residuals Ellipsoidal Grid Representation
         */
        msg_name = "Residuals Ellipsoidal Grid Representation";
        if (73 > rtcm->length) {
            // exact: 578 bits = 72.25 bytes -> 73 bytes
            bad_len = 73;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1023.sys_id_num = ugrab(8);
        rtcm->rtcmtypes.rtcm3_1023.shift_id_hori = (bool)ugrab(1);
        rtcm->rtcmtypes.rtcm3_1023.shift_id_vert = (bool)ugrab(1);
        rtcm->rtcmtypes.rtcm3_1023.lat_origin = sgrab(21) *
                                                PHASE_CORRECTION_RESOLUTION /
                                                DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1023.lon_origin = sgrab(22) *
                                                PHASE_CORRECTION_RESOLUTION /
                                                DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1023.lat_extension = ugrab(12) *
                                                   PHASE_CORRECTION_RESOLUTION /
                                                   DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1023.lon_extension = ugrab(12) *
                                                   PHASE_CORRECTION_RESOLUTION /
                                                   DEG_ARCSEC_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1023.lat_mean = sgrab(8) *
                                              TRANSLATION_MM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1023.lon_mean = sgrab(8) *
                                              TRANSLATION_MM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1023.hgt_mean = sgrab(15) * CM_RESOLUTION;
#define R1023 rtcm->rtcmtypes.rtcm3_1023.residuals[i]
        for (i = 0; i < RTCM3_GRID_SIZE; i++) {
            R1023.lat_res = sgrab(9) * RES_ARCSEC_RESOLUTION;
            R1023.lon_res = sgrab(9) * RES_ARCSEC_RESOLUTION;
            R1023.hgt_res = sgrab(9) * TRANSLATION_MM_RESOLUTION;
        }
#undef R1023
        rtcm->rtcmtypes.rtcm3_1023.interp_meth_id_hori = ugrab(2);
        rtcm->rtcmtypes.rtcm3_1023.interp_meth_id_vert = ugrab(2);
        rtcm->rtcmtypes.rtcm3_1023.grd_qual_id_hori = ugrab(3);
        rtcm->rtcmtypes.rtcm3_1023.grd_qual_id_vert = ugrab(3);
        rtcm->rtcmtypes.rtcm3_1023.mjd = ugrab(16);
        unknown = false;
        break;

    case 1024:
        /* RTCM 3.1
         * Residuals Plane Grid Representation
         */
        msg_name = "Residuals Plane Grid Representation";
        if (72 > rtcm->length) {
            // actually 72,75
            bad_len = 72;
            break;
        }
        break;

    case 1025:
        /* RTCM 3.1
         * Projection Parameters, Projection Types other than LCC2SP
         */
        msg_name = "Projection Parameters, Projection Types other "
                   "than LCC2SP";
        if (25 > rtcm->length) {
            // exact: 196 bits = 24.5 bytes -> 25 bytes
            bad_len = 25;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1025.sys_id_num = ugrab(8);
        rtcm->rtcmtypes.rtcm3_1025.projection_type = ugrab(6);
        rtcm->rtcmtypes.rtcm3_1025.lat_origin = sgrab(34) *
                                                PROJ_ORIGIN_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1025.lon_origin = sgrab(35) *
                                                PROJ_ORIGIN_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1025.add_sno = ugrab(30) *
                                             SCALE_PPM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1025.false_east = ugrab(36) *
                                                TRANSLATION_MM_RESOLUTION;
        rtcm->rtcmtypes.rtcm3_1025.false_north = ugrab(35) *
                                                 TRANSLATION_MM_RESOLUTION;
        unknown = false;
        break;

    case 1026:
        /* RTCM 3.1
         * Projection Parameters, Projection Type LCC2SP
         * (Lambert Conic Conformal)
         */
        msg_name = "Projection Parameters, Projection Type LCC2SP";
        if (29 > rtcm->length) {
            // actually 29.25
            bad_len = 29;
            break;
        }
        break;

    case 1027:
        /* RTCM 3.1
         * Projection Parameters, Projection Type OM (Oblique Mercator)
         */
        msg_name = "Projection Parameters, Projection Type OM";
        if (32 > rtcm->length) {
            // actually 32.25
            bad_len = 32;
            break;
        }
        break;

    case 1028:
        /* RTCM 3.1
         * Reserved for global to plate fixed transformation
         */
        msg_name = "Reserved, Global to Plate Transformation";
        break;

    case 1029:
        msg_name = "Text in UTF8 format";
        /* 9 bytes minimum
         * (max. 127 multibyte characters and max. 255 bytes)
         */
        if (9 > rtcm->length) {
            bad_len = 9;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1029.station_id = ugrab(12);
        rtcm->rtcmtypes.rtcm3_1029.mjd = ugrab(16);
        rtcm->rtcmtypes.rtcm3_1029.sod = ugrab(17);
        rtcm->rtcmtypes.rtcm3_1029.len = ugrab(7);
        n = ugrab(8);
        if ((9 + n) != rtcm->length) {
            bad_len = 9 + n;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1029.unicode_units = n;
        rtcm3_copy_string_field((char *)rtcm->rtcmtypes.rtcm3_1029.text,
                                sizeof(rtcm->rtcmtypes.rtcm3_1029.text),
                                buf + 12,
                                rtcm->rtcmtypes.rtcm3_1029.unicode_units);
        unknown = false;
        break;

    case 1030:
        /* RTCM 3.1
         * GPS Network RTK Residual Message
         */
        msg_name = "GPS Network RTK Residual";
        if (7 > rtcm->length) {
            // actually 7 + (6.125 * n)
            bad_len = 7;
            break;
        }
        break;

    case 1031:
        /* RTCM 3.1
         * GLONASS Network RTK Residual Message
         */
        msg_name = "GLONASS Network RTK Residual";
        if (6 > rtcm->length) {
            // actually 6.625 + (6.125 ( n)
            bad_len = 6;
            break;
        }
        break;

    case 1032:
        /* RTCM 3.1
         * Physical Reference Station Position message
         */
        msg_name = "Physical Reference Station Position";
        if (19 > rtcm->length) {
            // actually 19.5
            bad_len = 19;
            break;
        }
        break;

    case 1033:    // see note in header
        msg_name = "Receiver and Antenna Descriptor";
        /* Type1033 is a combined Message Types 1007 and 1008
         * and hence contains antenna descriptor and serial number
         * as well as receiver descriptor and serial number.
         */
        // TODO: rtklib has C code for this one.
        if (8 > rtcm->length) {
            bad_len = 8;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1033.station_id = ugrab(12);
        n = ugrab(8);
        if ((28 + n) > rtcm->length) {
            bad_len = 28 + n;
            break;
        }
        rtcm3_copy_string_field(rtcm->rtcmtypes.rtcm3_1033.descriptor,
                                sizeof(rtcm->rtcmtypes.rtcm3_1033.descriptor),
                                buf + 7, n);
        bitcount += 8 * n;
        rtcm->rtcmtypes.rtcm3_1033.setup_id = ugrab(8);
        n2 = ugrab(8);

        if ((8 + n + n2) > rtcm->length) {
            bad_len = 8 + n + n2;
            break;
        }
        rtcm3_copy_string_field(rtcm->rtcmtypes.rtcm3_1033.serial,
                                sizeof(rtcm->rtcmtypes.rtcm3_1033.serial),
                                buf + 9 + n, n2);
        bitcount += 8 * n2;
        n3 = ugrab(8);
        if ((8 + n + n2 + n3) > rtcm->length) {
            bad_len = 9 + n + n2 + n3;
            break;
        }
        rtcm3_copy_string_field(rtcm->rtcmtypes.rtcm3_1033.receiver,
                                sizeof(rtcm->rtcmtypes.rtcm3_1033.receiver),
                                buf + 10 + n + n2, n3);
        bitcount += 8 * n3;
        n4 = ugrab(8);

        if ((9 + n + n2 + n3 + n4) > rtcm->length) {
            bad_len = 9 + n + n2 + n3 + n4;
            break;
        }
        rtcm3_copy_string_field(rtcm->rtcmtypes.rtcm3_1033.firmware,
                                sizeof(rtcm->rtcmtypes.rtcm3_1033.firmware),
                                buf + 11 + n + n2 + n3, n4);
        // bitcount += 8 * n4;
        // TODO: next is receiver serial number
        unknown = false;
        break;

    case 1034:
        /* RTCM 3.2
         * GPS Network FKP Gradient Message
         */
        msg_name = "GPS Network FKP Gradient";
        if (6 > rtcm->length) {
            // not exactly: 6.125 + (8.25 * n)
            bad_len = 6;
            break;
        }
        break;

    case 1035:
        /* RTCM 3.2
         * GLONASS Network FKP Gradient Message
         */
        msg_name = "GLO Network FKP Gradient";
        if (5 > rtcm->length) {
            // not exactly: 5.75 + (8.25 * n)
            bad_len = 5;
            break;
        }
        break;

    case 1037:
        /* RTCM 3.2
         * GLONASS Ionospheric Correction Differences
         */
        msg_name = "GLO Ionospheric Correction Differences";
        if (9 > rtcm->length) {
            // not exactly: 9.125 + (3,5 * n)
            bad_len = 9;
            break;
        }
        break;

    case 1038:
        /* RTCM 3.2
         * GLONASS Geometric Correction Differences
         */
        msg_name = "GLO Geometric Correction Differences";
        if (9 > rtcm->length) {
            // not exactly: 9.125 + (4,5 * n)
            bad_len = 9;
            break;
        }
        break;

    case 1039:
        /* RTCM 3.2
         * GLONASS Combined Geometric and Ionospheric Correction Differences
         */
        msg_name = "GLONASS Combined Geometric and Ionospheric "
                   "Correction Differences";
        if (9 > rtcm->length) {
            // not exactly: 9.125 + (6.625 * n)
            bad_len = 9;
            break;
        }
        break;

    case 1042:
        /* RTCM 3.x - 1043
         * BeiDou Ephemeris
         * length 64
         */
        msg_name = "BD Ephemeris";
        if (64 != rtcm->length) {
            bad_len = 64;
            break;
        }
        break;

    case 1043:
        /* RTCM 3.x - 1043
         * SBAS Ephemeris
         * length 29
         */
        msg_name = "SBAS Ephemeris";
        if (29 != rtcm->length) {
            bad_len = 29;
            break;
        }
        break;

    case 1044:
        /* RTCM 3.x - 1044
         * QZSS ephemeris
         * length 61
         */
        // TODO: rtklib has C code for this one.
        msg_name = "QZSS Ephemeris";
        if (61 != rtcm->length) {
            bad_len = 61;
            break;
        }
        break;

    case 1045:
        /* RTCM 3.2 - 1045
         * Galileo F/NAV Ephemeris Data
         * 62 bytes
         */
        // TODO: rtklib has C code for this one.
        msg_name = "GAL F/NAV Ephemeris Data";
        if (62 != rtcm->length) {
            bad_len = 62;
            break;
        }
        break;

    case 1046:
        /* RTCM 3.x - 1046
         * Galileo I/NAV Ephemeris Data
         * length 63
         */
        // TODO: rtklib has C code for this one.
        msg_name = "GAL I/NAV Ephemeris Data";
        if (63 != rtcm->length) {
            bad_len = 63;
            break;
        }
        break;

    case 1057:
        /* RTCM 3.2
         * SSR GPS Orbit Correction
         */
        msg_name = "SSR GPS Orbit Correction";
        if (8 > rtcm->length) {
            // not exactly: 8.5 + (6.875 * n)
            bad_len = 8;
            break;
        }
        break;

    case 1058:
        /* RTCM 3.2
         * SSR GPS Clock Correction
         */
        msg_name = "SSR GPS Clock Correction";
        if (8 > rtcm->length) {
            // not exactly: 8.375 + (9.5 * n)
            bad_len = 8;
            break;
        }
        break;

    case 1059:
        /* RTCM 3.2
         * SSR GPS Code Bias
         */
        msg_name = "SSR GPS Code Bias";
        if (8 > rtcm->length) {
            // not exactly: 8.375 + (1.375 * n) + (2.375 * ??)
            bad_len = 8;
            break;
        }
        break;

    case 1060:
        /* RTCM 3.2
         * SSR GPS Combined Orbit and Clock Correction
         */
        msg_name = "SSR GPS Combined Orbit and Clock Correction";
        if (8 > rtcm->length) {
            // not exactly: 8.5 + (25.625 * n)
            bad_len = 8;
            break;
        }
        break;

    case 1061:
        /* RTCM 3.2
         * SSR GPS URA
         */
        msg_name = "SSR GPS URA";
        if (8 > rtcm->length) {
            // not exactly: 8.375 + (1.5 * n)
            bad_len = 8;
            break;
        }
        break;

    case 1062:
        /* RTCM 3.2
         * SSR GPS High Rate Clock Correction
         */
        msg_name = "SSR GPS High Rate Clock Correction";
        if (8 > rtcm->length) {
            // not exactly: 8.375 + (3.5 * n)
            bad_len = 8;
            break;
        }
        break;

    case 1063:
        /* RTCM 3.2
         * SSR GLO Orbit Correction
         */
        msg_name = "SSR GLO Orbit Correction";
        if (8 > rtcm->length) {
            // not exactly: 8.125 + (16.75 * n)
            bad_len = 8;
            break;
        }
        break;

    case 1064:
        /* RTCM 3.2
         * SSR GLO Clock Correction
         */
        msg_name = "SSR GLO Clock Correction";
        if (8 > rtcm->length) {
            // not exactly: 8.125 + (9.37 * n)
            bad_len = 8;
            break;
        }
        break;

    case 1065:
        /* RTCM 3.2
         * SSR GLO Code Correction
         */
        msg_name = "SSR GLO ode Correction";
        if (8 > rtcm->length) {
            // not exactly: 8 + (1.25 * n) + (2.375 * ??)
            bad_len = 8;
            break;
        }
        break;

    case 1066:
        /* RTCM 3.2
         * SSR GLO Combined Orbit and Clock Correction
         */
        msg_name = "SSR GLO Combined Orbit and Clock Correction";
        if (8 > rtcm->length) {
            // not exactly: 8.125 + (25.5 * n)
            bad_len = 8;
            break;
        }
        break;

    case 1067:
        /* RTCM 3.2
         * SSR GLO URA
         */
        msg_name = "SSR GLO URA";
        if (8 > rtcm->length) {
            // not exactly: 8 + (1.375 * n)
            bad_len = 8;
            break;
        }
        break;

    case 1068:
        /* RTCM 3.2
         * SSR GPS High Rate Clock Correction
         */
        msg_name = "SSR GLO High Rate Clock Correction";
        if (8 > rtcm->length) {
            // not exactly: 8 + (3.375 * n)
            bad_len = 8;
            break;
        }
        break;

    case 1070:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1071:
        // RTCM 3.2
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GPS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 1;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GPS MSM 1";
        break;

    case 1072:
        // RTCM 3.2
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GPS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 2;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GPS MSM 2";
        break;

    case 1073:
        /* RTCM 3.2
         * GPS Multi Signal Message 3
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GPS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 3;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GPS MSM 3";
        break;

    case 1074:
        /* RTCM 3.2
         * GPS Multi Signal Message 4
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GPS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 4;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GPS MSM 4";
        break;

    case 1075:
        /* RTCM 3.2
         * GPS Multi Signal Message 5
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GPS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 5;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GPS MSM 5";
        break;

    case 1076:
        /* RTCM 3.2
         * GPS Multi Signal Message 6
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GPS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 6;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GPS MSM 6";
        break;

    case 1077:
        /* RTCM 3.2 - 1077
         * GPS Multi Signal Message 7
         * Full GPS pseudo-ranges, carrier phases, Doppler and
         * signal strength (high resolution)
         * min length 438
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GPS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 7;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GPS MSM7";
        break;

    case 1078:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1079:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1080:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1081:
        /* RTCM 3.2
         * GLONASS Multi Signal Message 1
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GLO;
        rtcm->rtcmtypes.rtcm3_msm.msm = 1;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GLO MSM 1";
        break;

    case 1082:
        /* RTCM 3.2
         * GLONASS Multi Signal Message 2
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GLO;
        rtcm->rtcmtypes.rtcm3_msm.msm = 2;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GLO MSM 2";
        break;

    case 1083:
        /* RTCM 3.2
         * GLONASS Multi Signal Message 4
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GLO;
        rtcm->rtcmtypes.rtcm3_msm.msm = 3;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GLO MSM 3";
        break;

    case 1084:
        /* RTCM 3.2
         * GLONASS Multi Signal Message 4
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GLO;
        rtcm->rtcmtypes.rtcm3_msm.msm = 4;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GLO MSM 4";
        break;

    case 1085:
        /* RTCM 3.2
         * GLONASS Multi Signal Message 5
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GLO;
        rtcm->rtcmtypes.rtcm3_msm.msm = 5;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GLO MSM 5";
        break;

    case 1086:
        /* RTCM 3.2
         * GLONASS Multi Signal Message 6
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GLO;
        rtcm->rtcmtypes.rtcm3_msm.msm = 6;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GLO MSM 6";
        break;

    case 1087:
        /* RTCM 3.2 - 1087
         * GLONASS Multi Signal Message 7
         * Full GLONASS pseudo-ranges, carrier phases, Doppler and
         * signal strength (high resolution)
         * length 417 or 427
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GLO;
        rtcm->rtcmtypes.rtcm3_msm.msm = 7;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GLO MSM 7";
        break;

    case 1088:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1089:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1090:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1091:
        /* RTCM 3.2
         * Galileo Multi Signal Message 1
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GAL;
        rtcm->rtcmtypes.rtcm3_msm.msm = 1;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GAL MSM 1";
        break;

    case 1092:
        /* RTCM 3.2
         * Galileo Multi Signal Message 2
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GAL;
        rtcm->rtcmtypes.rtcm3_msm.msm = 2;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GAL MSM 2";
        break;

    case 1093:
        /* RTCM 3.2
         * Galileo Multi Signal Message 3
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GAL;
        rtcm->rtcmtypes.rtcm3_msm.msm = 3;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GAL MSM 3";
        break;

    case 1094:
        /* RTCM 3.2
         * Galileo Multi Signal Message 4
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GAL;
        rtcm->rtcmtypes.rtcm3_msm.msm = 4;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GAL MSM 4";
        break;

    case 1095:
        /* RTCM 3.2
         * Galileo Multi Signal Message 5
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GAL;
        rtcm->rtcmtypes.rtcm3_msm.msm = 5;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GAL MSM 5";
        break;

    case 1096:
        /* RTCM 3.2
         * Galileo Multi Signal Message 6
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GAL;
        rtcm->rtcmtypes.rtcm3_msm.msm = 6;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GAL MSM 6";
        break;

    case 1097:
        /* RTCM 3.2 - 1097
         * Galileo Multi Signal Message 7
         * Full Galileo pseudo-ranges, carrier phases, Doppler and
         * signal strength (high resolution)
         * length 96
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_GAL;
        rtcm->rtcmtypes.rtcm3_msm.msm = 7;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "GAL MSM 7";
        break;

    case 1098:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1099:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1100:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1101:
        /* RTCM 3.3
         * SBAS Multi Signal Message 1
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_SBAS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 1;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "SBAS MSM 1";
        break;

    case 1102:
        /* RTCM 3.3
         * SBAS Multi Signal Message 2
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_SBAS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 2;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "SBAS MSM 2";
        break;

    case 1103:
        /* RTCM 3.3
         * SBAS Multi Signal Message 3
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_SBAS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 3;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "SBAS MSM 3";
        break;

    case 1104:
        /* RTCM 3.3
         * SBAS Multi Signal Message 4
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_SBAS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 4;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "SBAS MSM 4";
        break;

    case 1105:
        /* RTCM 3.3
         * SBAS Multi Signal Message 5
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_SBAS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 5;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "SBAS MSM 5";
        break;

    case 1106:
        /* RTCM 3.3
         * SBAS Multi Signal Message 6
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_SBAS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 6;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "SBAS MSM 6";
        break;

    case 1107:
        /* RTCM 3.3 - 1107
         * 'Multiple Signal Message
         * Full SBAS pseudo-ranges, carrier phases, Doppler and
         * signal strength (high resolution)
         * length 96
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_SBAS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 7;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "SBAS MSM 7";
        break;

    case 1108:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1109:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1110:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1111:
        /* RTCM 3.3
         * QZSS Multi Signal Message 1
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_QZSS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 1;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "QZSS MSM 1";
        break;

    case 1112:
        /* RTCM 3.3
         * QZSS Multi Signal Message 2
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_QZSS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 2;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "QZSS MSM 2";
        break;

    case 1113:
        /* RTCM 3.3
         * QZSS Multi Signal Message 3
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_QZSS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 3;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "QZSS MSM 3";
        break;

    case 1114:
        /* RTCM 3.3
         * QZSS Multi Signal Message 4
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_QZSS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 4;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "QZSS MSM 4";
        break;

    case 1115:
        /* RTCM 3.3
         * QZSS Multi Signal Message 5
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_QZSS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 5;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "QZSS MSM 5";
        break;

    case 1116:
        /* RTCM 3.3
         * QZSS Multi Signal Message 6
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_QZSS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 6;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "QZSS MSM 6";
        break;

    case 1117:
        /* RTCM 3.3
         * QZSS Multi Signal Message 7
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_QZSS;
        rtcm->rtcmtypes.rtcm3_msm.msm = 7;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "QZSS MSM 7";
        break;

    case 1118:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1119:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1120:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1121:
        /* RTCM 3.2 A.1
         * BD Multi Signal Message 1
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_BD;
        rtcm->rtcmtypes.rtcm3_msm.msm = 1;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "BD MSM 1";
        break;

    case 1122:
        /* RTCM 3.2 A.1
         * BD Multi Signal Message 2
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_BD;
        rtcm->rtcmtypes.rtcm3_msm.msm = 2;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "BD MSM 2";
        break;

    case 1123:
        /* RTCM 3.2 A.1
         * BD Multi Signal Message 3
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_BD;
        rtcm->rtcmtypes.rtcm3_msm.msm = 3;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "BD MSM 3";
        break;

    case 1124:
        /* RTCM 3.2 A.1
         * BD Multi Signal Message 4
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_BD;
        rtcm->rtcmtypes.rtcm3_msm.msm = 4;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "BD MSM 4";
        break;

    case 1125:
        /* RTCM 3.2 A.1
         * BeiDou Multi Signal Message 5
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_BD;
        rtcm->rtcmtypes.rtcm3_msm.msm = 5;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "BD MSM 5";
        break;

    case 1126:
        /* RTCM 3.2 A.1
         * BeiDou Multi Signal Message 6
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_BD;
        rtcm->rtcmtypes.rtcm3_msm.msm = 6;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "BD MSM 6";
        break;

    case 1127:
        /* RTCM 3.2 A.1
         * BeiDou Multi Signal Message 7
         */
        rtcm->rtcmtypes.rtcm3_msm.gnssid = GNSSID_BD;
        rtcm->rtcmtypes.rtcm3_msm.msm = 7;
        unknown = rtcm3_decode_msm(context, rtcm, buf);
        msg_name = "BD MSM 7";
        break;

    case 1128:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1229:
        /* RTCM 3.x
         * Reserved for MSM
         */
        msg_name = "Reserved for MSM";
        break;

    case 1230:
        /* RTCM 3.2
         * GLONASS L1 and L2, C/A and P, Code-Phase Biases.
         */
        msg_name = "GLO L1 and L2 Code-Phase Biases";
        unknown = false;
        if (4 > rtcm->length) {
            // 29 header bits + 16 bits per set bit in signals_mask
            bad_len = 4;
            break;
        }
        rtcm->rtcmtypes.rtcm3_1230.station_id = ugrab(12);
        rtcm->rtcmtypes.rtcm3_1230.bias_indicator = ugrab(1);
        (void)ugrab(1);    // reserved
        rtcm->rtcmtypes.rtcm3_1230.signals_mask = ugrab(3);
        n = ((rtcm->rtcmtypes.rtcm3_1230.signals_mask & 1) ? 1 : 0) +
            ((rtcm->rtcmtypes.rtcm3_1230.signals_mask & 2) ? 1 : 0) +
            ((rtcm->rtcmtypes.rtcm3_1230.signals_mask & 4) ? 1 : 0);
        if (BITS_TO_BYTES(29 + (16 * n)) > rtcm->length) {
            bad_len = BITS_TO_BYTES(29 + (16 * n));
            break;
        }
        // actual mask order is undocumented...
        if (1 & rtcm->rtcmtypes.rtcm3_1230.signals_mask) {
            rtcm->rtcmtypes.rtcm3_1230.l1_ca_bias = ugrab(16);
        }
        if (2 & rtcm->rtcmtypes.rtcm3_1230.signals_mask) {
            rtcm->rtcmtypes.rtcm3_1230.l1_p_bias = ugrab(16);
        }
        if (4 & rtcm->rtcmtypes.rtcm3_1230.signals_mask) {
            rtcm->rtcmtypes.rtcm3_1230.l2_ca_bias = ugrab(16);
        }
        if (8 & rtcm->rtcmtypes.rtcm3_1230.signals_mask) {
            rtcm->rtcmtypes.rtcm3_1230.l2_p_bias = ugrab(16);
        }
        break;

// Message Types 4001 — 4060 Are Reserved

    case 4062:
        /* RTCM 3.3
         * Geely Proprietary
         */
        msg_name = "Geely Proprietary";
        break;

    case 4063:
        /* RTCM 3.3
         * CHC Navigation (CHCNAV) Proprietary
         */
        msg_name = "CHC Navigation (CHCNAV) Proprietary";
        break;

    case 4064:
        /* RTCM 3.3
         * NTLab Proprietary
         */
        msg_name = "NTLab Proprietary";
        break;

    case 4065:
        /* RTCM 3.3
         * Allystar Technology (Shenzhen) Co. Ltd. Proprietary
         *
         * sub-id:
         *    0    Reference stations PVT, requires MSM7.
         *    1    Navigation PVT Solyution
         *    2    Attitude Determination (multi antenna)
         *    0x0a Raw Sensor measurements.
         */
        msg_name = "Allystar Technology (Shenzhen) Co. Ltd. Proprietary";
        break;

    case 4066:
        /* RTCM 3.3
         * Lantmateriet Proprietary
         */
        msg_name = "Lantmateriet Proprietary";
        break;

    case 4067:
        /* RTCM 3.x
         * China Transport telecommunications & Information Center Proprietary
         */
        msg_name = "China Transport telecommunications & Information "
                   "Center Proprietary";
        break;

    case 4068:
        /* RTCM 3.3
         * Qianxun Location Networks Co. Ltd Proprietary
         */
        msg_name = "Qianxun Location Networks Co. Ltd Proprietary";
        break;

    case 4069:
        /* RTCM 3.3
         * VERIPOS Ltd Proprietary
         */
        msg_name = "VERIPOS Ltd Proprietary";
        break;

    case 4070:
        /* RTCM 3.3
         * Wuhan MengXin Technology
         */
        msg_name = "Wuhan MengXin Technology Proprietary";
        break;

    case 4071:
        /* RTCM 3.3
         * Wuhan Navigation and LBS
         */
        msg_name = "Wuhan Navigation and LBS Proprietary";
        break;

    case 4072:
        /* RTCM 3.x
         * u-blox Proprietary
         * Mitsubishi Electric Corp Proprietary
         * 4072.0 Reference station PVT (u-blox proprietary)
         * 4072.1 Additional reference station information (u-blox proprietary)
         */
        msg_name = "u-blox Proprietary";
        break;

    case 4073:
        /* RTCM 3.x
         * Unicore Communications Proprietary
         */
        msg_name = "Alberding GmbH Proprietary";
        break;

    case 4075:
        /* RTCM 3.x
         * Alberding GmbH Proprietary
         */
        msg_name = "Alberding GmbH Proprietary";
        break;

    case 4076:
        /* RTCM 3.x
         * International GNSS Service Proprietary, www.igs.org
         */
        if (22 > rtcm->length) {
            // need 76 bits, 9.5 bytes
            bad_len = 22;
            break;
        }

        msg_name = "International GNSS Service Proprietary";
        unknown = rtcm3_4076(context, rtcm, buf);
        break;

    case 4077:
        /* RTCM 3.x
         * Hemisphere GNSS Proprietary
         */
        msg_name = "Hemisphere GNSS Proprietary";
        break;

    case 4078:
        /* RTCM 3.x
         * ComNav Technology Proprietary
         */
        msg_name = "ComNav Technology Proprietary";
        break;

    case 4079:
        /* RTCM 3.x
         * SubCarrier Systems Corp Proprietary
         */
        msg_name = "SubCarrier Systems Corp Proprietary";
        break;

    case 4080:
        /* RTCM 3.x
         * NavCom Technology, Inc.
         */
        msg_name = "NavCom Technology, Inc.";
        break;

    case 4081:
        /* RTCM 3.x
         * Seoul National Universtiry GNSS Lab Proprietary
         */
        msg_name = "Seoul National Universtiry GNSS Lab Proprietery";
        break;

    case 4082:
        /* RTCM 3.x
         * Cooperative Research Centre for Spatial Information Proprietary
         */
        msg_name = "Cooperative Research Centre for Spatial Information "
                   "Proprietary";
        break;

    case 4083:
        /* RTCM 3.x
         * German Aerospace Center Proprietary
         */
        msg_name = "German Aerospace Center Proprietary";
        break;

    case 4084:
        /* RTCM 3.x
         * Geodetics Inc Proprietary
         */
        msg_name = "Geodetics Inc Proprietary";
        break;

    case 4085:
        /* RTCM 3.x
         * European GNSS Supervisory Authority Proprietary
         */
        msg_name = "European GNSS Supervisory Authority Proprietary";
        break;

    case 4086:
        /* RTCM 3.x
         * InPosition GmbH Proprietary
         */
        msg_name = "InPosition GmbH Proprietary";
        break;

    case 4087:
        /* RTCM 3.x
         * Fugro Proprietary
         */
        msg_name = "Fugro Proprietary";
        break;

    case 4088:
        /* RTCM 3.x
         * IfEN GmbH Proprietary
         */
        msg_name = "IfEN GmbH Proprietary";
        break;

    case 4089:
        /* RTCM 3.x
         * Septentrio Satellite Navigation Proprietary
         */
        msg_name = "Septentrio Satellite Navigation Proprietary";
        break;

    case 4090:
        /* RTCM 3.x
         * Geo++ Proprietary
         */
        msg_name = "Geo++ Proprietary";
        break;

    case 4091:
        /* RTCM 3.x
         * Topcon Positioning Systems Proprietary
         */
        msg_name = "Topcon Positioning Systems Proprietary";
        break;

    case 4092:
        /* RTCM 3.x
         * Leica Geosystems Proprietary
         */
        msg_name = "Leica Geosystems Proprietary";
        break;

    case 4093:
        /* RTCM 3.x
         * NovAtel Proprietary
         */
        msg_name = "NovAtel Pr.orietary";
        break;

    case 4094:
        /* RTCM 3.x
         * Trimble Proprietary
         */
        msg_name = "Trimble Proprietary";
        break;

    case 4095:
        /* RTCM 3.x
         * Ashtech/Magellan Proprietary
         */
        msg_name = "Ashtech/Magellan Proprietary";
        break;

    case 63:
        // dunno what this is.  Length 64
        FALLTHROUGH
    default:
        break;
    }
#undef RANGEDIFF
#undef GPS_PSEUDORANGE
#undef sgrab
#undef ugrab
    if (0 != bad_len) {
        GPSD_LOG(LOG_WARN, &context->errout,
                 "RTCM3: type %d (%s) bad n %u length %u s/b %u\n",
                 rtcm->type,  msg_name, n, rtcm->length, bad_len);
        rtcm->length = 0;              // set to zero to prevent JSON decode
        return;
    }
    if (unknown) {
        /*
         * Leader bytes, message length, and checksum won't be copied.
         * The first 12 bits of the copied payload will be the type field.
         */
        rtcm3_copy_string_field((char *)rtcm->rtcmtypes.data,
                                sizeof(rtcm->rtcmtypes.data),
                                buf + 3, rtcm->length);
        GPSD_LOG(LOG_PROG, &context->errout,
                 "RTCM3: %d (%s) Undecoded, length %u\n",
                 rtcm->type, msg_name, rtcm->length);
    } else {
        GPSD_LOG(LOG_PROG, &context->errout,
                 "RTCM3: %d (%s) length %u\n",
                 rtcm->type, msg_name, rtcm->length);
    }
}

// vim: set expandtab shiftwidth=4
