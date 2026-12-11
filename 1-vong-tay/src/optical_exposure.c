/* SafeWear integration using existing LibDriver LED-register API.
 * Not a calibration algorithm. Bounded trial: no infinite gain hunting. */
#include "optical_exposure.h"
void sw_exposure_init(sw_exposure *s,uint32_t now){
 s->red=0x20;s->ir=0x18;s->changes=0;s->last_change_ms=now;
 s->have_good=0;s->last_good_ms=now;
 s->red_clip_streak=s->ir_clip_streak=0;
}
void sw_exposure_note_good(sw_exposure *s,uint32_t candidate_ms){s->have_good=1;s->last_good_ms=candidate_ms;}
void sw_exposure_observe(sw_exposure *s,uint32_t red,uint32_t ir){
 red&=0x3ffffUL;ir&=0x3ffffUL;
 if(red>=250000U){if(s->red_clip_streak<3)s->red_clip_streak++;}else s->red_clip_streak=0;
 if(ir>=250000U){if(s->ir_clip_streak<3)s->ir_clip_streak++;}else s->ir_clip_streak=0;
}
int sw_exposure_relieve(const sw_exposure *s,uint32_t now,uint8_t *red,uint8_t *ir){
 *red=s->red;*ir=s->ir;
 if(now-s->last_change_ms<1000U)return 0;
 if(s->red_clip_streak>=3 && s->red>SW_EXPOSURE_MIN_LED)*red=s->red>=SW_EXPOSURE_MIN_LED+SW_EXPOSURE_STEP?s->red-SW_EXPOSURE_STEP:SW_EXPOSURE_MIN_LED;
 if(s->ir_clip_streak>=3 && s->ir>SW_EXPOSURE_MIN_LED)*ir=s->ir>=SW_EXPOSURE_MIN_LED+SW_EXPOSURE_STEP?s->ir-SW_EXPOSURE_STEP:SW_EXPOSURE_MIN_LED;
 return *red!=s->red || *ir!=s->ir;
}
int sw_exposure_propose(const sw_exposure *s,uint32_t now,int good,
 uint32_t rdc,uint32_t idc,uint32_t rac,uint32_t iac,uint8_t *red,uint8_t *ir){
 int prefer_red;
 *red=s->red;*ir=s->ir;
 if(good || s->changes>=4 || now-s->last_change_ms<12000U)return 0;
 /* Do not throw away an eight-second window after one brief RF rejection. */
 if(s->have_good && now-s->last_good_ms<10000U)return 0;
 /* No-contact data must not drive increasing LED current. */
 if(rdc<1000U || idc<1000U || !rac || !iac)return 0;
 if(rdc>230000U && s->red>SW_EXPOSURE_MIN_LED){*red=s->red>=SW_EXPOSURE_MIN_LED+SW_EXPOSURE_STEP?s->red-SW_EXPOSURE_STEP:SW_EXPOSURE_MIN_LED;return 1;}
 if(idc>230000U && s->ir>SW_EXPOSURE_MIN_LED){*ir=s->ir>=SW_EXPOSURE_MIN_LED+SW_EXPOSURE_STEP?s->ir-SW_EXPOSURE_STEP:SW_EXPOSURE_MIN_LED;return 1;}
 /* Prioritize the weaker ADC AC channel, not the expected SpO2 value. */
 prefer_red=rac<=iac;
 /* Predict DC after a step, keeping >=42k ADC counts below full scale.
  * This is a bounded linear estimate; clipping checks remain independent. */
 if(prefer_red && s->red && s->red<=SW_EXPOSURE_MAX_LED-SW_EXPOSURE_STEP && rdc*(s->red+SW_EXPOSURE_STEP)<=220000U*s->red){*red=s->red+SW_EXPOSURE_STEP;return 1;}
 /* Increasing the stronger channel cannot restore headroom in the weak one.
  * Do not reset a full window merely to fill the other channel's ADC range. */
 if(!prefer_red && s->ir && s->ir<=SW_EXPOSURE_MAX_LED-SW_EXPOSURE_STEP && idc*(s->ir+SW_EXPOSURE_STEP)<=220000U*s->ir){*ir=s->ir+SW_EXPOSURE_STEP;return 1;}
 return 0;
}
void sw_exposure_commit(sw_exposure *s,uint32_t now,uint8_t red,uint8_t ir){
 s->red=red;s->ir=ir;s->last_change_ms=now;s->changes++;
 s->red_clip_streak=s->ir_clip_streak=0;
 s->have_good=0;
}
