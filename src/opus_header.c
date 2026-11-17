/* Copyright (C)2012 Xiph.Org Foundation
   File: opus_header.c

   Redistribution and use in source and binary forms, with or without
   modification, are permitted provided that the following conditions
   are met:

   - Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.

   - Redistributions in binary form must reproduce the above copyright
   notice, this list of conditions and the following disclaimer in the
   documentation and/or other materials provided with the distribution.

   THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
   ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
   LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
   A PARTICULAR PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE FOUNDATION OR
   CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
   EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
   PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
   PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
   LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
   NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
   SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#ifdef HAVE_CONFIG_H
# include "config.h"
#endif

#include "opus_header.h"
#include "opusenc.h"
#include <string.h>
#include <stdio.h>

/* Header contents:
  - "OpusHead" (64 bits)
  - version number (8 bits)
  - Channels C (8 bits)
  - Pre-skip (16 bits)
  - Sampling rate (32 bits)
  - Gain in dB (16 bits, S7.8)
  - Mapping (8 bits, 0=single stream (mono/stereo) 1=Vorbis mapping,
             2=ambisonics, 3=projection ambisonics, 4..239: reserved,
             240..254: experiments, 255: multistream with no mapping)

  - if (mapping != 0)
     - N = total number of streams (8 bits)
     - M = number of paired streams (8 bits)
     - if (mapping != a projection family)
       - C times channel origin
          - if (C<2*M)
             - stream = byte/2
             - if (byte&0x1 == 0)
                 - left
               else
                 - right
          - else
             - stream = byte-M
    - else
       - D demixing matrix (C*(N+M)*16 bits)
*/

typedef struct {
   unsigned char *data;
   int maxlen;
   int pos;
} Packet;

static int write_uint32(Packet *p, opus_uint32 val)
{
   if (p->pos>p->maxlen-4)
      return 0;
   p->data[p->pos  ] = (val    ) & 0xFF;
   p->data[p->pos+1] = (val>> 8) & 0xFF;
   p->data[p->pos+2] = (val>>16) & 0xFF;
   p->data[p->pos+3] = (val>>24) & 0xFF;
   p->pos += 4;
   return 1;
}

static int write_uint16(Packet *p, opus_uint16 val)
{
   if (p->pos>p->maxlen-2)
      return 0;
   p->data[p->pos  ] = (val    ) & 0xFF;
   p->data[p->pos+1] = (val>> 8) & 0xFF;
   p->pos += 2;
   return 1;
}

static int write_chars(Packet *p, const unsigned char *str, int nb_chars)
{
   int i;
   if (p->pos>p->maxlen-nb_chars)
      return 0;
   for (i=0;i<nb_chars;i++)
      p->data[p->pos++] = str[i];
   return 1;
}

static int write_matrix_chars(Packet *p, const OpusGenericEncoder *st)
{
#ifdef OPUS_HAVE_OPUS_PROJECTION_H
  opus_int32 size;
  int ret;
  ret=opeint_encoder_ctl(st, OPUS_PROJECTION_GET_DEMIXING_MATRIX_SIZE(&size));
  if (ret != OPUS_OK) return 0;
  if (size>p->maxlen-p->pos) return 0;
  ret=opeint_encoder_ctl(st, OPUS_PROJECTION_GET_DEMIXING_MATRIX(&p->data[p->pos], size));
  if (ret != OPUS_OK) return 0;
  p->pos += size;
  return 1;
#else
  (void)p;
  (void)st;
  return 0;
#endif
}

int opeint_opus_header_get_size(const OpusHeader *h)
{
  int len=0;
  if (opeint_use_projection(h->channel_mapping))
  {
    /* 19 bytes from fixed header,
     * 2 bytes for nb_streams & nb_coupled,
     * 2 bytes per cell of demixing matrix, where:
     *    rows=channels, cols=nb_streams+nb_coupled
     */
    len=21+(h->channels*(h->nb_streams+h->nb_coupled)*2);
  }
  else
  {
    /* 19 bytes from fixed header,
     * 2 bytes for nb_streams & nb_coupled,
     * 1 byte per channel
     */
    len=21+h->channels;
  }
  return len;
}

int opeint_opus_header_to_packet(const OpusHeader *h, unsigned char *packet, int len, const OpusGenericEncoder *st)
{
   int i;
   Packet p;
   unsigned char ch;

   p.data = packet;
   p.maxlen = len;
   p.pos = 0;
   if (len<19)return 0;
   if (!write_chars(&p, (const unsigned char*)"OpusHead", 8))
      return 0;
   /* Version is 1 */
   ch = 1;
   if (!write_chars(&p, &ch, 1))
      return 0;

   ch = h->channels;
   if (!write_chars(&p, &ch, 1))
      return 0;

   if (!write_uint16(&p, h->preskip))
      return 0;

   if (!write_uint32(&p, h->input_sample_rate))
      return 0;

   if (opeint_use_projection(h->channel_mapping))
   {
#ifdef OPUS_HAVE_OPUS_PROJECTION_H
      opus_int32 matrix_gain;
      int ret;
      ret=opeint_encoder_ctl(st, OPUS_PROJECTION_GET_DEMIXING_MATRIX_GAIN(&matrix_gain));
      if (ret != OPUS_OK) return 0;
      if (!write_uint16(&p, h->gain + matrix_gain))
         return 0;
#else
      return 0;
#endif
   }
   else
   {
      if (!write_uint16(&p, h->gain))
         return 0;
   }

   ch = h->channel_mapping;
   if (!write_chars(&p, &ch, 1))
      return 0;

   if (h->channel_mapping != 0)
   {
      ch = h->nb_streams;
      if (!write_chars(&p, &ch, 1))
         return 0;

      ch = h->nb_coupled;
      if (!write_chars(&p, &ch, 1))
         return 0;

      /* Multi-stream support */
      if (opeint_use_projection(h->channel_mapping))
      {
        if (!write_matrix_chars(&p, st))
           return 0;
      }
      else
      {
        for (i=0;i<h->channels;i++)
        {
          if (!write_chars(&p, &h->stream_map[i], 1))
             return 0;
        }
      }
   }

   return p.pos;
}

/*
 Comments will be stored in the Vorbis style.
 It is described in the "Structure" section of
    http://www.xiph.org/ogg/vorbis/doc/v-comment.html

 However, Opus and other non-vorbis formats omit the "framing_bit".

The comment header is decoded as follows:
  1) [vendor_length] = read an unsigned integer of 32 bits
  2) [vendor_string] = read a UTF-8 vector as [vendor_length] octets
  3) [user_comment_list_length] = read an unsigned integer of 32 bits
  4) iterate [user_comment_list_length] times {
     5) [length] = read an unsigned integer of 32 bits
     6) this iteration's user comment = read a UTF-8 vector as [length] octets
     }
  7) done.
*/

#define readint(buf, base) (((buf[base+3]<<24)&0xff000000)| \
                           ((buf[base+2]<<16)&0xff0000)| \
                           ((buf[base+1]<<8)&0xff00)| \
                           (buf[base]&0xff))
#define writeint(buf, base, val) do{ buf[base+3]=((val)>>24)&0xff; \
                                     buf[base+2]=((val)>>16)&0xff; \
                                     buf[base+1]=((val)>>8)&0xff; \
                                     buf[base]=(val)&0xff; \
                                 }while(0)

void opeint_comment_init(char **comments, int* length, const char *vendor_string)
{
  /*The 'vendor' field should be the actual encoding library used.*/
  int vendor_length=strlen(vendor_string);
  int user_comment_list_length=0;
  int len=8+4+vendor_length+4;
  char *p=(char*)malloc(len);
  if (p == NULL) {
    len=0;
  } else {
    memcpy(p, "OpusTags", 8);
    writeint(p, 8, vendor_length);
    memcpy(p+12, vendor_string, vendor_length);
    writeint(p, 12+vendor_length, user_comment_list_length);
  }
  *length=len;
  *comments=p;
}

int opeint_comment_add(char **comments, int* length, const char *tag, const char *val)
{
  char* p=*comments;
  int vendor_length=readint(p, 8);
  int user_comment_list_length=readint(p, 8+4+vendor_length);
  size_t tag_len=(tag?strlen(tag)+1:0);
  size_t val_len=strlen(val);
  size_t newlen=(size_t)(*length)+4+tag_len+val_len;

  /*The comment packet length has to fit in a signed 32-bit integer.
    Reject the comment up-front instead of overflowing and writing a
    corrupt packet that can no longer be rolled back.*/
  if (newlen > 0x7FFFFFFF) return 1;
  p=(char*)realloc(p, newlen);
  if (p == NULL) return 1;

  writeint(p, *length, (int)(tag_len+val_len)); /* length of comment */
  if(tag){
    memcpy(p+*length+4, tag, tag_len);        /* comment tag */
    (p+*length+4)[tag_len-1] = '=';           /* separator */
  }
  memcpy(p+*length+4+tag_len, val, val_len);  /* comment */
  writeint(p, 8+4+vendor_length, user_comment_list_length+1);
  *comments=p;
  *length=(int)newlen;
  return 0;
}

void opeint_comment_pad(char **comments, int* length, int amount)
{
  if(amount>0){
    int i;
    int newlen;
    char* p=*comments;
    /*Don't let the padding computation overflow.*/
    if (*length > 0x7FFFFFFF-amount-255) return;
    /*Make sure there is at least amount worth of padding free, and
       round up to the maximum that fits in the current ogg segments.*/
    newlen=(*length+amount+255)/255*255-1;
    p=realloc(p,newlen);
    if (p == NULL) return;
    for(i=*length;i<newlen;i++)p[i]=0;
    *comments=p;
    *length=newlen;
  }
}

#undef readint
#undef writeint

/*The routines below validate a complete OpusTags packet *before* any of it
  is written to the output, so that a broken comment (in particular a broken
  METADATA_BLOCK_PICTURE) fails while there is still nothing to roll back.*/

static opus_uint32 opeint_read_u32_le(const char *buf)
{
  return ((opus_uint32)(unsigned char)buf[0])
       | ((opus_uint32)(unsigned char)buf[1]<<8)
       | ((opus_uint32)(unsigned char)buf[2]<<16)
       | ((opus_uint32)(unsigned char)buf[3]<<24);
}

static opus_uint32 opeint_read_u32_be(const char *buf)
{
  return ((opus_uint32)(unsigned char)buf[0]<<24)
       | ((opus_uint32)(unsigned char)buf[1]<<16)
       | ((opus_uint32)(unsigned char)buf[2]<<8)
       | ((opus_uint32)(unsigned char)buf[3]);
}

static int opeint_base64_value(int c)
{
  if (c>='A'&&c<='Z') return c-'A';
  if (c>='a'&&c<='z') return c-'a'+26;
  if (c>='0'&&c<='9') return c-'0'+52;
  if (c=='+') return 62;
  if (c=='/') return 63;
  return -1;
}

/*Case-insensitive comparison limited to ASCII, matching the rules for
  Vorbis comment field names.*/
static int opeint_key_matches(const char *entry, const char *key, int key_len)
{
  int i;
  for(i=0;i<key_len;i++){
    int a=entry[i];
    int b=key[i];
    if(a>='a'&&a<='z')a-='a'-'A';
    if(b>='a'&&b<='z')b-='a'-'A';
    if(a!=b)return 0;
  }
  return 1;
}

/*Validate a base64-encoded METADATA_BLOCK_PICTURE payload, including the
  internal consistency of the decoded FLAC picture block. Decoding is done
  into a temporary buffer so nothing is emitted on failure.*/
static int opeint_validate_picture_data(const char *data, int length)
{
  unsigned char *dec;
  size_t decoded_len;
  size_t pos;
  size_t mime_len;
  size_t desc_len;
  size_t data_len;
  int pad;
  int i;
  if (length<=0||(length&3)!=0) return OPE_INVALID_PICTURE;
  /*Padding is only allowed at the very end, and at most two characters.*/
  pad=0;
  if (data[length-1]=='=') pad++;
  if (pad&&data[length-2]=='=') pad++;
  for(i=0;i<length-pad;i++){
    if (opeint_base64_value(data[i])<0) return OPE_INVALID_PICTURE;
  }
  for(i=length-pad;i<length;i++){
    if (data[i]!='=') return OPE_INVALID_PICTURE;
  }
  decoded_len=(size_t)(length>>2)*3-pad;
  /*A FLAC picture block has 32 bytes of fixed-size fields at a minimum.*/
  if (decoded_len<32) return OPE_INVALID_PICTURE;
  dec=(unsigned char *)malloc(decoded_len);
  if (dec==NULL) return OPE_ALLOC_FAIL;
  {
    size_t out;
    out=0;
    for(i=0;i<length;i+=4){
      int v0=opeint_base64_value(data[i]);
      int v1=opeint_base64_value(data[i+1]);
      int v2=i+2<length-pad?opeint_base64_value(data[i+2]):0;
      int v3=i+3<length-pad?opeint_base64_value(data[i+3]):0;
      dec[out++]=(unsigned char)(v0<<2|v1>>4);
      if (i+2<length-pad) dec[out++]=(unsigned char)(v1<<4|v2>>2);
      if (i+3<length-pad) dec[out++]=(unsigned char)(v2<<6|v3);
    }
  }
  /*Check that the variable-length fields of the picture block add up to
    exactly the decoded size.*/
  mime_len=opeint_read_u32_be((char *)dec+4);
  pos=8+mime_len;
  if (pos>decoded_len-4) goto invalid;
  desc_len=opeint_read_u32_be((char *)dec+pos);
  pos+=4+desc_len;
  if (pos>decoded_len-20) goto invalid;
  data_len=opeint_read_u32_be((char *)dec+pos+16);
  pos+=20;
  if (data_len!=decoded_len-pos) goto invalid;
  free(dec);
  return OPE_OK;
invalid:
  free(dec);
  return OPE_INVALID_PICTURE;
}

int opeint_comment_validate(const char *comments, int length)
{
  opus_uint32 vendor_length;
  opus_uint32 count;
  opus_uint32 i;
  size_t pos;
  if (comments==NULL||length<16) return OPE_BAD_ARG;
  if (memcmp(comments,"OpusTags",8)!=0) return OPE_BAD_ARG;
  vendor_length=opeint_read_u32_le(comments+8);
  pos=12;
  if ((size_t)vendor_length>(size_t)length-pos-4) return OPE_BAD_ARG;
  pos+=vendor_length;
  count=opeint_read_u32_le(comments+pos);
  pos+=4;
  for(i=0;i<count;i++){
    opus_uint32 entry_len;
    const char *entry;
    if ((size_t)length-pos<4) return OPE_BAD_ARG;
    entry_len=opeint_read_u32_le(comments+pos);
    if ((size_t)entry_len>(size_t)length-pos-4) return OPE_BAD_ARG;
    entry=comments+pos+4;
    /*A METADATA_BLOCK_PICTURE comment must hold a valid base64-encoded
      picture block; catch broken ones now rather than after the output
      has been opened and partially written.*/
    if (entry_len>=23&&opeint_key_matches(entry,"METADATA_BLOCK_PICTURE",22)
     &&entry[22]=='='){
      int ret;
      ret=opeint_validate_picture_data(entry+23,(int)entry_len-23);
      if (ret!=OPE_OK) return ret;
    }
    pos+=4+entry_len;
  }
  if (pos!=(size_t)length) return OPE_BAD_ARG;
  return OPE_OK;
}

