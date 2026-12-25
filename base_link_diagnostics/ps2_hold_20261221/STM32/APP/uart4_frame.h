#ifndef FY_UART4_FRAME_H
#define FY_UART4_FRAME_H
/* A bounded decoder with independent storage. No shared receive timer. */
typedef struct {
    unsigned char bytes[80];
    unsigned char used;
} MotionFrame;
static int frame_byte(MotionFrame *f, unsigned char byte)
{
    unsigned char i, checksum = 0;
    if (!f->used && byte != 0xcc) return 0;
    f->bytes[f->used++] = byte;
    if (f->used == 1) return 0;
    if (f->bytes[1] < 5 || f->bytes[1] > sizeof(f->bytes)) {
        f->used = 0;
        return 0;
    }
    if (f->used < f->bytes[1]) return 0;
    for (i=0; i<f->used; ++i) checksum ^= f->bytes[i];
    f->used = 0;
    return checksum == 0;
}
#endif
