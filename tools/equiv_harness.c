/* Host-side harness used by check_equivalence.py: reads 10 raw ADC values per
 * line from stdin, prints "state position left right" per line. */
#include <stdio.h>
#include "line_follow.h"
#include "tuning.h"
int main(void){
  tuning_load_defaults();
  line_cal_t cal; line_cal_defaults(&cal);
  line_follow_t lf; lf_reset(&lf);
  uint16_t raw[10]; line_reading_t rd; motor_cmd_t c;
  while(1){ for(int i=0;i<10;i++){ unsigned v; if(scanf("%u",&v)!=1) return 0; raw[i]=v; }
    line_process(&cal,raw,&rd); int st=lf_step(&lf,&rd,&g_tune,CONTROL_PERIOD_MS*0.001f,&c);
    printf("%d %.4f %.4f %.4f\n",st,rd.position,c.left,c.right); if(st==2){lf_reset(&lf);} }
}
