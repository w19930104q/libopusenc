/* Regression test: comment validation, pagination and error propagation
   must happen before any output is produced.

   - Encodes a fixed (deterministic) WAV with several comment sizes.
   - Verifies every Ogg page CRC, the packet/page ordering (OpusHead alone
     on the BOS page, OpusTags starting on the next page) and the
     round-trip of all tags, including a METADATA_BLOCK_PICTURE.
   - Verifies that broken picture comments fail at encoder creation time
     and leave a zero-length (or non-existent) output file. */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <sys/stat.h>

#include "opusenc.h"

#define RATE 48000
#define CHANNELS 2
#define NSAMPLES 24000 /* 0.5 s */

static int failures = 0;

#define CHECK(cond, ...) do { \
    if (!(cond)) { \
      printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); \
      failures++; \
    } \
  } while (0)

/* ------------------------------------------------------------------ */
/* Fixed WAV input                                                     */
/* ------------------------------------------------------------------ */

static void gen_pcm(opus_int16 *pcm, int nsamples) {
  /* Deterministic signal: two sines plus an LCG dither, so the input is
     identical on every run without needing a checked-in file. */
  uint32_t st = 12345;
  int i;
  for (i = 0; i < nsamples; i++) {
    double t = (double)i/RATE;
    double l = 10000.0*sin(2*M_PI*440.0*t) + 5000.0*sin(2*M_PI*1234.5*t);
    double r = 10000.0*cos(2*M_PI*440.0*t) + 5000.0*sin(2*M_PI*997.5*t);
    st = st*1664525u + 1013904223u;
    l += (double)((st>>16)&0x7f) - 64;
    st = st*1664525u + 1013904223u;
    r += (double)((st>>16)&0x7f) - 64;
    pcm[2*i+0] = (opus_int16)(l > 32767 ? 32767 : l < -32768 ? -32768 : l);
    pcm[2*i+1] = (opus_int16)(r > 32767 ? 32767 : r < -32768 ? -32768 : r);
  }
}

static void put_le16(unsigned char *p, unsigned v) {
  p[0] = (unsigned char)v; p[1] = (unsigned char)(v>>8);
}
static void put_le32(unsigned char *p, uint32_t v) {
  p[0] = (unsigned char)v; p[1] = (unsigned char)(v>>8);
  p[2] = (unsigned char)(v>>16); p[3] = (unsigned char)(v>>24);
}
static uint32_t get_le32(const unsigned char *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}
static uint32_t get_be32(const unsigned char *p) {
  return ((uint32_t)p[0]<<24) | ((uint32_t)p[1]<<16) | ((uint32_t)p[2]<<8) | (uint32_t)p[3];
}

static int write_wav(const char *path, const opus_int16 *pcm, int nsamples) {
  unsigned char hdr[44];
  FILE *f = fopen(path, "wb");
  uint32_t data_len = (uint32_t)nsamples*CHANNELS*2;
  if (!f) return -1;
  memcpy(hdr, "RIFF", 4); put_le32(hdr+4, 36+data_len); memcpy(hdr+8, "WAVE", 4);
  memcpy(hdr+12, "fmt ", 4); put_le32(hdr+16, 16); put_le16(hdr+20, 1);
  put_le16(hdr+22, CHANNELS); put_le32(hdr+24, RATE);
  put_le32(hdr+28, RATE*CHANNELS*2); put_le16(hdr+32, CHANNELS*2);
  put_le16(hdr+34, 16);
  memcpy(hdr+36, "data", 4); put_le32(hdr+40, data_len);
  if (fwrite(hdr, 1, 44, f) != 44) { fclose(f); return -1; }
  if (fwrite(pcm, 2, (size_t)nsamples*CHANNELS, f) != (size_t)nsamples*CHANNELS) {
    fclose(f); return -1;
  }
  return fclose(f);
}

/* Read back the fixed WAV; only supports the canonical 44-byte header we
   write ourselves, which is all this test needs. */
static int read_wav(const char *path, opus_int16 *pcm, int max_samples, int *nsamples_out) {
  unsigned char hdr[44];
  FILE *f = fopen(path, "rb");
  uint32_t data_len;
  if (!f) return -1;
  if (fread(hdr, 1, 44, f) != 44) { fclose(f); return -1; }
  if (memcmp(hdr, "RIFF", 4) || memcmp(hdr+8, "WAVE", 4) ||
      memcmp(hdr+12, "fmt ", 4) || memcmp(hdr+36, "data", 4)) { fclose(f); return -1; }
  if (hdr[22] != CHANNELS || get_le32(hdr+24) != RATE || hdr[34] != 16) { fclose(f); return -1; }
  data_len = get_le32(hdr+40);
  if (data_len/ (CHANNELS*2) > (uint32_t)max_samples) { fclose(f); return -1; }
  if (fread(pcm, 2, data_len/2, f) != data_len/2) { fclose(f); return -1; }
  fclose(f);
  *nsamples_out = (int)(data_len/(CHANNELS*2));
  return 0;
}

/* ------------------------------------------------------------------ */
/* Ogg container verification                                          */
/* ------------------------------------------------------------------ */

static uint32_t crc_table[256];
static int crc_table_ready = 0;

static uint32_t ogg_crc(const unsigned char *data, size_t len) {
  uint32_t r = 0;
  size_t i;
  if (!crc_table_ready) {
    int k;
    for (k = 0; k < 256; k++) {
      uint32_t c = (uint32_t)k<<24;
      int j;
      for (j = 0; j < 8; j++) c = (c<<1) ^ ((c&0x80000000u) ? 0x04c11db7u : 0);
      crc_table[k] = c;
    }
    crc_table_ready = 1;
  }
  for (i = 0; i < len; i++) r = (r<<8) ^ crc_table[((r>>24)&0xff) ^ data[i]];
  return r;
}

static int b64val(int c) {
  if (c >= 'A' && c <= 'Z') return c-'A';
  if (c >= 'a' && c <= 'z') return c-'a'+26;
  if (c >= '0' && c <= '9') return c-'0'+52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

static unsigned char *b64decode(const unsigned char *s, size_t len, size_t *out_len) {
  unsigned char *out;
  size_t o = 0, i;
  int pad = 0;
  if (len == 0 || (len&3)) return NULL;
  if (s[len-1] == '=') pad++;
  if (pad && s[len-2] == '=') pad++;
  out = malloc(len/4*3 + 1);
  if (!out) return NULL;
  for (i = 0; i < len; i += 4) {
    int v0 = b64val(s[i]);
    int v1 = b64val(s[i+1]);
    int v2 = i+2 < len-(size_t)pad ? b64val(s[i+2]) : 0;
    int v3 = i+3 < len-(size_t)pad ? b64val(s[i+3]) : 0;
    if (v0 < 0 || v1 < 0 || v2 < 0 || v3 < 0) { free(out); return NULL; }
    out[o++] = (unsigned char)(v0<<2 | v1>>4);
    if (i+2 < len-(size_t)pad) out[o++] = (unsigned char)(v1<<4 | v2>>2);
    if (i+3 < len-(size_t)pad) out[o++] = (unsigned char)(v2<<6 | v3);
  }
  *out_len = o;
  return out;
}

static char *b64encode(const unsigned char *d, size_t len) {
  static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t olen = (len+2)/3*4;
  char *out = malloc(olen+1);
  size_t i, o = 0;
  if (!out) return NULL;
  for (i = 0; i+3 <= len; i += 3) {
    out[o++] = T[d[i]>>2];
    out[o++] = T[(d[i]&3)<<4 | d[i+1]>>4];
    out[o++] = T[(d[i+1]&15)<<2 | d[i+2]>>6];
    out[o++] = T[d[i+2]&63];
  }
  if (len-i == 1) {
    out[o++] = T[d[i]>>2];
    out[o++] = T[(d[i]&3)<<4];
    out[o++] = '=';
    out[o++] = '=';
  } else if (len-i == 2) {
    out[o++] = T[d[i]>>2];
    out[o++] = T[(d[i]&3)<<4 | d[i+1]>>4];
    out[o++] = T[(d[i+1]&15)<<2];
    out[o++] = '=';
  }
  out[o] = 0;
  return out;
}

typedef struct {
  char **comments;          /* expected "TAG=value" strings, in order */
  int ncomments;
  const unsigned char *pic; /* expected decoded picture data, or NULL */
  size_t pic_size;
  const char *pic_desc;
  int expect_continuation;  /* require at least one continued page */
} expect_t;

/* Parse and check the OpusTags packet. */
static void check_tags(const unsigned char *t, size_t tlen, const expect_t *exp) {
  uint32_t vlen, count, i;
  size_t pos;
  int found_pic = 0;
  CHECK(tlen >= 16 && !memcmp(t, "OpusTags", 8), "OpusTags signature");
  if (tlen < 16 || memcmp(t, "OpusTags", 8)) return;
  vlen = get_le32(t+8);
  pos = 12;
  CHECK((size_t)vlen <= tlen-pos-4, "vendor length in bounds");
  if ((size_t)vlen > tlen-pos-4) return;
  pos += vlen;
  count = get_le32(t+pos);
  pos += 4;
  CHECK(count == (uint32_t)exp->ncomments, "comment count %u == %d", count, exp->ncomments);
  for (i = 0; i < count; i++) {
    uint32_t elen;
    const unsigned char *e;
    CHECK(tlen-pos >= 4, "entry %u length in bounds", i);
    if (tlen-pos < 4) return;
    elen = get_le32(t+pos);
    CHECK((size_t)elen <= tlen-pos-4, "entry %u in bounds", i);
    if ((size_t)elen > tlen-pos-4) return;
    e = t+pos+4;
    if (i < (uint32_t)exp->ncomments) {
      size_t want = strlen(exp->comments[i]);
      CHECK(elen == want && !memcmp(e, exp->comments[i], want),
            "comment %u round-trips (%zu bytes)", i, want);
    }
    if (elen >= 23 && !memcmp(e, "METADATA_BLOCK_PICTURE=", 23)) {
      found_pic = 1;
      if (exp->pic) {
        size_t dlen = 0;
        unsigned char *d = b64decode(e+23, elen-23, &dlen);
        CHECK(d != NULL, "picture base64 decodes");
        if (d) {
          uint32_t mlen, desclen, datalen;
          size_t p;
          CHECK(dlen >= 32, "picture block at least 32 bytes");
          CHECK(get_be32(d) == 3, "picture type 3 (got %u)", get_be32(d));
          mlen = get_be32(d+4);
          CHECK(mlen == 9 && !memcmp(d+8, "image/png", 9), "picture mime image/png");
          p = 8+mlen;
          desclen = get_be32(d+p);
          CHECK(desclen == strlen(exp->pic_desc) && !memcmp(d+p+4, exp->pic_desc, desclen),
                "picture description round-trips");
          p += 4+desclen;
          CHECK(p+20 <= dlen, "picture fixed fields in bounds");
          datalen = get_be32(d+p+16);
          CHECK(datalen == exp->pic_size, "picture data length %u == %zu",
                datalen, exp->pic_size);
          CHECK(p+20+datalen == dlen, "picture block size consistent");
          CHECK(!memcmp(d+p+20, exp->pic, exp->pic_size < datalen ? exp->pic_size : datalen),
                "picture data round-trips byte-for-byte");
          free(d);
        }
      }
    }
    pos += 4+elen;
  }
  CHECK(exp->pic == NULL || found_pic, "METADATA_BLOCK_PICTURE present");
  /* Anything after the last entry is padding and must be zero. */
  for (; pos < tlen; pos++) {
    if (t[pos] != 0) { CHECK(0, "comment padding is zeroed"); break; }
  }
}

/* Walk all pages of the file: verify CRCs, page ordering and reassemble
   the first two packets (OpusHead, OpusTags). */
static void check_file(const char *path, const expect_t *exp) {
  FILE *f;
  unsigned char *buf;
  long flen;
  size_t pos = 0;
  uint32_t pageno = 0;
  int have_serial = 0;
  uint32_t serial = 0;
  int packet_idx = 0;
  unsigned char *cur = NULL;
  size_t cur_len = 0, cur_cap = 0;
  long cur_start_page = -1;
  unsigned char pkt0[64];
  size_t pkt0_len = 0;
  long pkt0_page = -1;
  int packets_on_page0 = 0;
  unsigned char *pkt1 = NULL;
  size_t pkt1_len = 0;
  long pkt1_page = -1;
  int saw_continuation = 0;
  int saw_eos = 0;
  long last_page = -1;

  f = fopen(path, "rb");
  CHECK(f != NULL, "open %s", path);
  if (!f) return;
  fseek(f, 0, SEEK_END);
  flen = ftell(f);
  fseek(f, 0, SEEK_SET);
  CHECK(flen > 0, "%s is non-empty", path);
  buf = malloc(flen > 0 ? flen : 1);
  if (fread(buf, 1, flen, f) != (size_t)flen) { CHECK(0, "read %s", path); }
  fclose(f);

  while (pos < (size_t)flen) {
    const unsigned char *h;
    unsigned char *page_copy;
    int flags, nsegs, continued;
    uint32_t crc, got_crc, seq, sno;
    size_t body = 0, hlen, off;
    int i;
    CHECK((size_t)flen-pos >= 27, "page %u header truncated", pageno);
    if ((size_t)flen-pos < 27) break;
    h = buf+pos;
    CHECK(!memcmp(h, "OggS", 4), "page %u capture pattern", pageno);
    CHECK(h[4] == 0, "page %u stream structure version", pageno);
    if (memcmp(h, "OggS", 4)) break;
    flags = h[5];
    sno = get_le32(h+14);
    seq = get_le32(h+18);
    crc = get_le32(h+22);
    nsegs = h[26];
    CHECK((size_t)flen-pos >= 27+(size_t)nsegs, "page %u lacing truncated", pageno);
    if ((size_t)flen-pos < 27+(size_t)nsegs) break;
    for (i = 0; i < nsegs; i++) body += h[27+i];
    hlen = 27+(size_t)nsegs;
    CHECK((size_t)flen-pos >= hlen+body, "page %u body truncated", pageno);
    if ((size_t)flen-pos < hlen+body) break;
    /* CRC over the whole page with the CRC field zeroed. */
    page_copy = malloc(hlen+body);
    memcpy(page_copy, h, hlen+body);
    memset(page_copy+22, 0, 4);
    got_crc = ogg_crc(page_copy, hlen+body);
    free(page_copy);
    CHECK(got_crc == crc, "page %u CRC (got %08x, want %08x)", pageno, got_crc, crc);
    if (!have_serial) { serial = sno; have_serial = 1; }
    CHECK(sno == serial, "page %u serial matches", pageno);
    CHECK(seq == pageno, "page sequence %u == %u", seq, pageno);
    if (pageno == 0) CHECK(flags&2, "BOS flag on first page");
    else CHECK(!(flags&2), "no BOS flag on page %u", pageno);
    continued = flags&1;
    if (continued) saw_continuation = 1;
    CHECK(!continued || cur_len > 0, "page %u continued without pending packet", pageno);
    CHECK(continued || cur_len == 0, "page %u drops pending packet", pageno);
    if (flags&4) saw_eos = 1;
    /* Reassemble packets from the segment table. */
    off = 0;
    for (i = 0; i < nsegs; i++) {
      int lace = h[27+i];
      if (cur_len == 0) cur_start_page = pageno;
      if (cur_len+lace > cur_cap) {
        cur_cap = (cur_len+lace)*2+256;
        cur = realloc(cur, cur_cap);
      }
      memcpy(cur+cur_len, h+hlen+off, lace);
      cur_len += lace;
      off += lace;
      if (lace < 255) {
        /* Packet complete. */
        if (packet_idx == 0) {
          pkt0_len = cur_len < sizeof(pkt0) ? cur_len : sizeof(pkt0);
          memcpy(pkt0, cur, pkt0_len);
          pkt0_page = cur_start_page;
          if (pageno == 0) packets_on_page0++;
        } else if (packet_idx == 1) {
          pkt1 = malloc(cur_len);
          memcpy(pkt1, cur, cur_len);
          pkt1_len = cur_len;
          pkt1_page = cur_start_page;
        }
        packet_idx++;
        cur_len = 0;
      }
    }
    last_page = pageno;
    pageno++;
    pos += hlen+body;
  }
  CHECK(pos == (size_t)flen, "pages consume the whole file");
  CHECK(cur_len == 0, "no dangling packet at end of file");
  CHECK(saw_eos, "EOS page present");
  CHECK(last_page >= 1, "at least two pages");
  /* Packet order: OpusHead alone on the BOS page, OpusTags next. */
  CHECK(pkt0_page == 0, "OpusHead on page 0 (got %ld)", pkt0_page);
  CHECK(pkt0_len >= 19 && !memcmp(pkt0, "OpusHead", 8), "packet 0 is OpusHead");
  CHECK(packets_on_page0 == 1, "OpusHead alone on BOS page");
  CHECK(pkt1_page == 1, "OpusTags starts on page 1 (got %ld)", pkt1_page);
  CHECK(pkt1 != NULL && pkt1_len >= 8 && !memcmp(pkt1, "OpusTags", 8), "packet 1 is OpusTags");
  CHECK(packet_idx > 2, "audio packets present (%d total)", packet_idx);
  if (exp->expect_continuation)
    CHECK(saw_continuation, "large comment packet spans continued pages");
  if (pkt1) {
    check_tags(pkt1, pkt1_len, exp);
    free(pkt1);
  }
  free(cur);
  free(buf);
}

/* ------------------------------------------------------------------ */
/* Encoding helpers                                                    */
/* ------------------------------------------------------------------ */

static int encode_file(const char *path, OggOpusComments *comments,
                       const opus_int16 *pcm, int nsamples, int *create_err) {
  int err = OPE_OK;
  int pos = 0;
  int ret;
  OggOpusEnc *enc = ope_encoder_create_file(path, comments, RATE, CHANNELS, 0, &err);
  if (!enc) {
    if (create_err) *create_err = err;
    return err;
  }
  while (pos < nsamples) {
    int chunk = nsamples-pos > 960 ? 960 : nsamples-pos;
    ret = ope_encoder_write(enc, pcm+(size_t)CHANNELS*pos, chunk);
    if (ret != OPE_OK) { ope_encoder_destroy(enc); return ret; }
    pos += chunk;
  }
  ret = ope_encoder_drain(enc);
  ope_encoder_destroy(enc);
  return ret;
}

static long file_size(const char *path) {
  struct stat st;
  if (stat(path, &st) != 0) return 0; /* missing file counts as zero-length */
  return (long)st.st_size;
}

static char *make_value(size_t len) {
  static const char alpha[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-. ";
  char *v = malloc(len+1);
  size_t i;
  for (i = 0; i < len; i++) v[i] = alpha[(i*31+7)%(sizeof(alpha)-1)];
  v[len] = 0;
  return v;
}

/* ------------------------------------------------------------------ */

int main(void) {
  char dir[] = "/tmp/ope_comments_testXXXXXX";
  char wavpath[256], outpath[256];
  opus_int16 *pcm;
  int nsamples = 0;
  static const size_t sizes[] = { 100, 65536, 1000000 };
  unsigned si;
  int ret;

  if (!mkdtemp(dir)) { printf("FAIL: mkdtemp\n"); return 1; }
  snprintf(wavpath, sizeof(wavpath), "%s/fixed.wav", dir);

  pcm = malloc((size_t)NSAMPLES*CHANNELS*sizeof(*pcm));
  gen_pcm(pcm, NSAMPLES);
  CHECK(write_wav(wavpath, pcm, NSAMPLES) == 0, "write fixed WAV");
  CHECK(read_wav(wavpath, pcm, NSAMPLES, &nsamples) == 0 && nsamples == NSAMPLES,
        "read fixed WAV back");

  /* Round-trip at several comment sizes, including packets that must be
     paginated across continued Ogg pages. */
  for (si = 0; si < sizeof(sizes)/sizeof(*sizes); si++) {
    OggOpusComments *c = ope_comments_create();
    char *val = make_value(sizes[si]);
    char *entry = malloc(sizes[si]+16);
    char *expected[2];
    expect_t exp;
    sprintf(entry, "COMMENT=%s", val);
    expected[0] = (char *)"TITLE=fixed wav comment test";
    expected[1] = entry;
    CHECK(ope_comments_add(c, "TITLE", "fixed wav comment test") == OPE_OK, "add TITLE");
    CHECK(ope_comments_add(c, "COMMENT", val) == OPE_OK, "add %zu-byte COMMENT", sizes[si]);
    snprintf(outpath, sizeof(outpath), "%s/size_%zu.opus", dir, sizes[si]);
    ret = encode_file(outpath, c, pcm, nsamples, NULL);
    CHECK(ret == OPE_OK, "encode with %zu-byte comment (%s)", sizes[si], ope_strerror(ret));
    memset(&exp, 0, sizeof(exp));
    exp.comments = expected;
    exp.ncomments = 2;
    exp.expect_continuation = sizes[si] > 60000;
    if (ret == OPE_OK) check_file(outpath, &exp);
    ope_comments_destroy(c);
    free(entry);
    free(val);
  }

  /* Picture added through the library API must round-trip. */
  {
    unsigned char png[1005];
    OggOpusComments *c;
    expect_t exp;
    char *expected[2];
    int i;
    memcpy(png, "\x89PNG\x0D\x0A\x1A\x0A", 8);
    for (i = 8; i < (int)sizeof(png); i++) png[i] = (unsigned char)(i*37+11);
    c = ope_comments_create();
    CHECK(ope_comments_add(c, "ARTIST", "picture test") == OPE_OK, "add ARTIST");
    ret = ope_comments_add_picture_from_memory(c, (char *)png, sizeof(png), 3, "cover");
    CHECK(ret == OPE_OK, "add picture from memory (%s)", ope_strerror(ret));
    snprintf(outpath, sizeof(outpath), "%s/picture.opus", dir);
    ret = encode_file(outpath, c, pcm, nsamples, NULL);
    CHECK(ret == OPE_OK, "encode with picture (%s)", ope_strerror(ret));
    expected[0] = (char *)"ARTIST=picture test";
    expected[1] = NULL; /* picture entry checked via exp.pic */
    memset(&exp, 0, sizeof(exp));
    /* The tags packet holds ARTIST plus the picture; check the first one
       directly and the picture through its decoded content. */
    {
      /* Rebuild the expected picture comment to compare the full entry. */
      size_t b64cap = (32+9+4+5+20+sizeof(png)+2)/3*4+1;
      char *pic_entry = malloc(23+b64cap+1);
      unsigned char *blk;
      size_t blen = 32+9+4+5+20+sizeof(png);
      char *b64;
      blk = malloc(blen);
      /* Build expected FLAC picture block: type 3, mime image/png,
         desc "cover", zero dimensions, data = png. */
#define PUT_BE32(p, v) do { (p)[0]=(unsigned char)((v)>>24); (p)[1]=(unsigned char)((v)>>16); \
        (p)[2]=(unsigned char)((v)>>8); (p)[3]=(unsigned char)(v); } while (0)
      PUT_BE32(blk+0, 3);
      PUT_BE32(blk+4, 9);
      memcpy(blk+8, "image/png", 9);
      PUT_BE32(blk+17, 5);
      memcpy(blk+21, "cover", 5);
      memset(blk+26, 0, 16);
      PUT_BE32(blk+42, (uint32_t)sizeof(png));
      memcpy(blk+46, png, sizeof(png));
      b64 = b64encode(blk, 46+sizeof(png));
      sprintf(pic_entry, "METADATA_BLOCK_PICTURE=%s", b64);
      expected[1] = pic_entry;
      exp.comments = expected;
      exp.ncomments = 2;
      exp.pic = png;
      exp.pic_size = sizeof(png);
      exp.pic_desc = "cover";
      if (ret == OPE_OK) check_file(outpath, &exp);
      free(pic_entry);
      free(b64);
      free(blk);
    }
    ope_comments_destroy(c);
  }

  /* A hand-built but valid METADATA_BLOCK_PICTURE comment string must be
     accepted (validation must not produce false positives). */
  {
    unsigned char blk[32];
    char *b64;
    OggOpusComments *c = ope_comments_create();
    memset(blk, 0, sizeof(blk));
    PUT_BE32(blk+0, 3);
    /* mime length 0, desc length 0, all dimensions 0, data length 0. */
    b64 = b64encode(blk, sizeof(blk));
    ret = ope_comments_add(c, "METADATA_BLOCK_PICTURE", b64);
    CHECK(ret == OPE_OK, "add manual picture comment");
    snprintf(outpath, sizeof(outpath), "%s/manual_picture.opus", dir);
    ret = encode_file(outpath, c, pcm, nsamples, NULL);
    CHECK(ret == OPE_OK, "encode with manual valid picture (%s)", ope_strerror(ret));
    ope_comments_destroy(c);
    free(b64);
  }

  /* Broken picture comments must fail at creation time, before anything
     is written: the output file must not exist or be zero-length. */
  {
    static const char *bad[] = {
      "!!!!",          /* invalid base64 characters */
      "QUJDRA",        /* length not a multiple of 4 */
      "QU=E",          /* padding in the middle */
      "QUJD",          /* decodes to less than a picture block header */
    };
    unsigned char badblk[32];
    char *badblock_b64;
    unsigned bi;
    memset(badblk, 0, sizeof(badblk));
    PUT_BE32(badblk+4, 0xFFFFFFFFu); /* mime length inconsistent with block size */
    badblock_b64 = b64encode(badblk, sizeof(badblk));
    for (bi = 0; bi <= sizeof(bad)/sizeof(*bad); bi++) {
      const char *payload = bi < sizeof(bad)/sizeof(*bad) ? bad[bi] : badblock_b64;
      OggOpusComments *c = ope_comments_create();
      int create_err = OPE_OK;
      OggOpusEnc *enc;
      CHECK(ope_comments_add(c, "METADATA_BLOCK_PICTURE", payload) == OPE_OK,
            "queue broken picture %u", bi);
      snprintf(outpath, sizeof(outpath), "%s/bad_%u.opus", dir, bi);
      remove(outpath);
      enc = ope_encoder_create_file(outpath, c, RATE, CHANNELS, 0, &create_err);
      CHECK(enc == NULL, "broken picture %u rejected at creation", bi);
      CHECK(create_err == OPE_INVALID_PICTURE,
            "broken picture %u gives OPE_INVALID_PICTURE (got %d)", bi, create_err);
      CHECK(file_size(outpath) == 0, "broken picture %u leaves zero-length output", bi);
      if (enc) ope_encoder_destroy(enc);
      ope_comments_destroy(c);
    }
    free(badblock_b64);
    /* The same path must still be usable after a rejected creation. */
    {
      OggOpusComments *c = ope_comments_create();
      snprintf(outpath, sizeof(outpath), "%s/bad_0.opus", dir);
      ret = encode_file(outpath, c, pcm, nsamples, NULL);
      CHECK(ret == OPE_OK && file_size(outpath) > 0,
            "output path reusable after rejected creation");
      ope_comments_destroy(c);
    }
  }

  free(pcm);
  if (failures) {
    printf("FAILED: %d check(s) failed\n", failures);
    return 1;
  }
  printf("ALL TESTS PASSED\n");
  return 0;
}
