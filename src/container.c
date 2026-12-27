#include "dreampeg.h"
#include <stdlib.h>
#include <string.h>

static uint32_t le32(const uint8_t *p) {
    return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}
static int64_t le64(const uint8_t *p) { return (int64_t)(le32(p) | (uint64_t)le32(p+4) << 32); }

int dcm_parse_header(const uint8_t *h, dcm_info_t *info) {
    if (memcmp(h,"DREAMPEG",8) || le32(h+8) != 1) return -1;
    *info = (dcm_info_t){le32(h+16), le32(h+20), le32(h+24), le32(h+28),
                         le32(h+32), le32(h+36), le32(h+40), le32(h+44)};
    return 0;
}
int dcm_parse_packet(const uint8_t *h, dcm_packet_t *p) {
    p->kind = le32(h); p->size = le32(h+4);
    p->pts = le64(h+8); p->dts = le64(h+16); p->flags = le32(h+24);
    return p->kind != 0; /* the all-zero header that ends the file */
}

int dcm_read_header(FILE *f, dcm_info_t *info) {
    uint8_t h[DCM_HEADER];
    return fread(h,1,sizeof h,f) == sizeof h ? dcm_parse_header(h,info) : -1;
}

int dcm_read_packet(FILE *f, dcm_packet_t *p, uint8_t **data, size_t *capacity) {
    uint8_t h[DCM_PACKET_HEADER];
    if (fread(h,1,sizeof h,f) != sizeof h) return -1;
    if (!dcm_parse_packet(h,p)) return 0;
    /* The payload and its padding to 32 bytes, in one read */
    size_t padded = DCM_PADDED(p->size);
    if (padded > *capacity) {
        uint8_t *grown = realloc(*data,padded);
        if (!grown) return -1;
        *data = grown; *capacity = padded;
    }
    return fread(*data,1,padded,f) == padded ? 1 : -1;
}
