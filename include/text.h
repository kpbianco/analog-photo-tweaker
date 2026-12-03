#ifndef APP_TEXT_H
#define APP_TEXT_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
static inline bool eq(const char *a,const char *b) {while(*a&&*a==*b){++a;++b;}return *a==*b;}
static inline bool u32(const char *s,uint32_t *v){uint32_t n=0;if(!*s)return false;while(*s){if(*s<'0'||*s>'9')return false;uint32_t d=(uint32_t)(*s++-'0');if(n>(UINT32_MAX-d)/10u)return false;n=n*10u+d;}*v=n;return true;}
static inline bool i32(const char *s,int32_t *v){bool neg=*s=='-';uint32_t n;if(neg)++s;if(!u32(s,&n)||n>INT32_MAX)return false;*v=neg?-(int32_t)n:(int32_t)n;return true;}
typedef struct {char *s;size_t n,cap;} text_buf;
static inline void add(text_buf *b,const char *s){while(*s&&b->n+1u<b->cap)b->s[b->n++]=*s++;b->s[b->n]=0;}
static inline void num(text_buf *b,uint32_t n){char a[11];size_t i=0;do{a[i++]=(char)('0'+n%10u);n/=10u;}while(n);while(i){char c[2]={a[--i],0};add(b,c);}}
static inline void field(text_buf *b,const char *s,uint32_t n){add(b,s);num(b,n);}
static inline void hexbyte(text_buf *b,uint8_t n){const char h[]="0123456789abcdef";char s[3]={h[n>>4],h[n&15u],0};add(b,s);}
static inline int unhex(char c){if(c>='0'&&c<='9')return c-'0';if(c>='a'&&c<='f')return c-'a'+10;if(c>='A'&&c<='F')return c-'A'+10;return -1;}
#endif
