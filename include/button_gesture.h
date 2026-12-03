#ifndef ACT_BUTTON_GESTURE_H
#define ACT_BUTTON_GESTURE_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {uint32_t since,released,repeat;bool pending,long_sent;unsigned clicks;} button_gesture;
/* Debounced input; held-at-boot rejected. Actions: 1 save, 2 bypass,
   3 next noise draft, 4 commit noise on release, 5 next brightness.
   Short sequences wait 350ms after release for the next press; the third
   short release commits immediately. Hold starts at 1s, repeats every 1.2s,
   and consumes the whole sequence (including preceding short clicks). */
static inline unsigned button_gesture_step(button_gesture *g,uint32_t now,bool accepted_press,bool held)
{
 if(accepted_press){
  unsigned expired=g->clicks&&(uint32_t)(now-g->released)>=350u?g->clicks:0u;
  if(expired)g->clicks=0u;
  g->since=now;g->pending=true;g->long_sent=false;
  if(expired)return expired;
 }
 if(g->pending){
  if(held){
   if(!g->long_sent&&(uint32_t)(now-g->since)>=1000u){g->long_sent=true;g->clicks=0u;g->repeat=now;return 3u;}
   if(g->long_sent&&(uint32_t)(now-g->repeat)>=1200u){g->repeat=now;return 3u;}
  }else{
   g->pending=false;
   if(g->long_sent){g->clicks=0u;return 4u;}
   if(++g->clicks==3u){g->clicks=0u;return 5u;}
   g->released=now;
  }
 }
 if(g->clicks&&!g->pending&&(uint32_t)(now-g->released)>=350u){unsigned action=g->clicks;g->clicks=0u;return action;}
 return 0u;
}
#endif
