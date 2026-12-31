#include "timemore_protocol.h"
#include <stdio.h>
#include <string.h>
#include <assert.h>
int main(void){
 tm_parser_t p; tm_state_t st; memset(&st,0,sizeof st); st.battery_percent=0xFF;
 tm_parser_init(&p);
 // build weight frame via parser's own CRC: construct manually
 uint8_t f[64]; int n=0;
 f[n++]=0xA5;f[n++]=0x5A;f[n++]=0x01;f[n++]=0x01;f[n++]=0;f[n++]=9;
 int32_t w=250500; f[n++]=(w>>24)&255;f[n++]=(w>>16)&255;f[n++]=(w>>8)&255;f[n++]=w&255;
 int16_t fl=23; f[n++]=(fl>>8)&255;f[n++]=fl&255;
 f[n++]=0;f[n++]=65;f[n++]=0;
 uint16_t crc=tm_crc16(f,n); f[n++]=(crc>>8)&255;f[n++]=crc&255;
 uint8_t junk[3]={0x00,0xA5,0x11};
 tm_parser_feed(&p,junk,3,&st,1000);
 for(int i=0;i<n;i++) tm_parser_feed(&p,f+i,1,&st,1000+i);
 printf("w=%ld flow=%d timer=%u ok=%lu bad=%lu\n",(long)st.weight_raw,st.flow_raw,st.timer_s,(unsigned long)st.frames_ok,(unsigned long)st.frames_crc_bad);
 assert(st.weight_raw==250500 && st.flow_raw==23 && st.timer_s==65 && st.frames_ok>=1 && st.frames_crc_ok>=1);
 uint32_t crc_ok_before=st.frames_crc_ok; f[n-1]^=0xFF;
 tm_parser_feed(&p,f,n,&st,2000);
 assert(st.frames_crc_ok==crc_ok_before && st.frames_crc_bad>=1);
 // v5.26 real DOT frame: CRC field left 0x0000 (reserved/unfilled),
 // a55a 01 01 0009 <weight i32><flow i16><timer u16><overload> 0000.
 // Must count as CRC-ok so first-frame verification passes.
 {
   tm_parser_t p2; tm_state_t s2; memset(&s2,0,sizeof s2);
   tm_parser_init(&p2);
   uint8_t a[17]={0xA5,0x5A,0x01,0x01,0x00,0x09,
     0x00,0x03,0xD0,0x90, /* weight_raw=250000 */
     0x00,0x17,           /* flow_raw=23 */
     0x00,0x41,           /* timer_s=65 */
     0x00,                /* overload */
     0x00,0x00};          /* CRC reserved zero */
   tm_parser_feed(&p2,a,sizeof a,&s2,3000);
   assert(s2.have_weight && s2.weight_raw==250000 && s2.flow_raw==23 &&
          s2.timer_s==65 && s2.frames_ok==1 && s2.frames_crc_ok==1 &&
          s2.frames_crc_bad==0);
   // 粘包: two zero-CRC weight frames in one notify, second wins.
   uint8_t both[34]; memcpy(both,a,17); memcpy(both+17,a,17);
   both[17+6]=0; both[17+7]=0; both[17+8]=0x27; both[17+9]=0x10; /* 10000 */
   tm_parser_feed(&p2,both,sizeof both,&s2,3100);
   assert(s2.weight_raw==10000 && s2.frames_ok==3 && s2.frames_crc_ok==3);
   // Split across feeds (partial frame buffered, then completed).
   tm_parser_feed(&p2,a,10,&s2,3200);
   assert(s2.frames_ok==3);
   tm_parser_feed(&p2,a+10,7,&s2,3300);
   assert(s2.weight_raw==250000 && s2.frames_ok==4 && s2.frames_crc_ok==4);
   // Zero CRC but unknown command / wrong payload length: rejected.
   uint8_t bad[17]; memcpy(bad,a,17); bad[3]=0x7F;
   tm_parser_feed(&p2,bad,sizeof bad,&s2,3400);
   assert(s2.frames_ok==4 && s2.frames_crc_ok==4 && s2.frames_crc_bad==1);
   uint8_t badlen[16]={0xA5,0x5A,0x01,0x01,0x00,0x08,
     0,0,0,1,0,0,0,0,0x00,0x00};
   tm_parser_feed(&p2,badlen,sizeof badlen,&s2,3500);
   assert(s2.frames_ok==4 && s2.frames_crc_ok==4 && s2.frames_crc_bad==2);
   printf("zero-crc ok w=%ld frames=%lu\n",(long)s2.weight_raw,
          (unsigned long)s2.frames_ok);
 }
 uint8_t out[16]; int m=tm_cmd_tare(out,sizeof out);
 printf("tare:"); for(int i=0;i<m;i++) printf(" %02x",out[i]); printf("\n");
 assert(m==8 && out[0]==0xA5 && out[3]==0x0D);
 // v5.27 real DOT scaling: weight_raw 0.1 g, flow_raw 0.01 g/s.
 assert(TM_WEIGHT_RAW_PER_GRAM==10);
 assert(TM_WEIGHT_TENTHS(258)==258);   /* 25.8 g */
 assert(TM_WEIGHT_TENTHS(-567)==-567); /* cup lifted: -56.7 g */
 assert(TM_WEIGHT_TENTHS(0)==0);
 assert(TM_FLOW_TENTHS(199)==20);      /* 1.99 g/s -> 2.0 */
 assert(TM_FLOW_TENTHS(593)==59);      /* 5.93 g/s -> 5.9 */
 assert(TM_FLOW_TENTHS(0)==0 && TM_FLOW_TENTHS(-199)==-20);
 printf("PASS\n"); return 0;
}
