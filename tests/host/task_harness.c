/* Build: gcc -std=gnu11 -Itests/host/stubs -Isrc/actuators tests/host/task_harness.c \
 *   src/actuators/loadcell.c src/actuators/loadcell_calc.c src/actuators/servo.c -lm */
/* Runs the real loadcell.c task on the host with fake FreeRTOS/ADS/PWM. */
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "loadcell.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"
#include "servo.h"
#include "ads1115.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"

static uint32_t t_ms; static jmp_buf out; static void (*task_fn)(void*);
static uint16_t pwm_level; static double w_true = 400.0;  /* 350 g preload + seeds, LOADCELL_WIRING 0 */ static int ads_fail;
static int prev_servo; static unsigned seeds_dropped;
/* FreeRTOS */
BaseType_t xTaskCreate(void (*f)(void*), const char*n, uint32_t s, void*a, UBaseType_t p, TaskHandle_t*h){(void)n;(void)s;(void)a;(void)p;(void)h;task_fn=f;return 1;}
static void script(void);
void vTaskDelayUntil(TickType_t*l, TickType_t d){(void)l; for(uint32_t i=0;i<d;i++){t_ms++;} script(); if(t_ms>40000) longjmp(out,1);}
void vTaskDelay(TickType_t d){(void)d;} TickType_t xTaskGetTickCount(void){return t_ms;}
SemaphoreHandle_t xSemaphoreCreateMutex(void){return (void*)1;} BaseType_t xSemaphoreTake(SemaphoreHandle_t m, TickType_t t){(void)m;(void)t;return 1;} BaseType_t xSemaphoreGive(SemaphoreHandle_t m){(void)m;return 1;}
static loadcell_stroke_t q[8]; static int qn;
QueueHandle_t xQueueCreate(UBaseType_t a, UBaseType_t b){(void)a;(void)b;return (void*)1;}
BaseType_t xQueueSend(QueueHandle_t h, const void*p, TickType_t t){(void)h;(void)t; if(qn<8){memcpy(&q[qn++],p,sizeof q[0]);return 1;} return 0;}
BaseType_t xQueueReceive(QueueHandle_t h, void*p, TickType_t t){(void)h;(void)t; if(!qn) return 0; memcpy(p,&q[0],sizeof q[0]); memmove(q,q+1,sizeof q[0]*(size_t)(--qn)); return 1;}
/* pico */
absolute_time_t get_absolute_time(void){return t_ms;} uint32_t to_ms_since_boot(absolute_time_t a){return (uint32_t)a;}
uint32_t clock_get_hz(int c){(void)c;return 150000000u;} void gpio_set_function(uint p,int f){(void)p;(void)f;}
uint pwm_gpio_to_slice_num(uint p){return (p>>1)&7u;} pwm_config pwm_get_default_config(void){pwm_config c={0,0,0};return c;}
void pwm_config_set_clkdiv(pwm_config*c,float d){(void)c;(void)d;} void pwm_config_set_wrap(pwm_config*c,uint16_t w){(void)c;(void)w;}
void pwm_init(uint s,pwm_config*c,bool e){(void)s;(void)c;(void)e;} void pwm_set_gpio_level(uint p,uint16_t l){(void)p;pwm_level=l;} void pwm_set_enabled(uint s,bool e){(void)s;(void)e;}
void i2c_bus0_init(void){} bool ads1115_init(void){return true;}
bool ads1115_read_single(uint8_t a, uint8_t ch, ads1115_fsr_t f, int16_t *raw){(void)a;
  if(f!=ADS1115_FSR_1V024) return false;
  if(ch!=0) return false; if(ads_fail){ads_fail--;return false;}
  /* servo moved to DROP (2000 us) -> one 0.35 g seed leaves */
  if(pwm_level==2000 && prev_servo!=2000){ w_true -= 0.35; seeds_dropped++; }
  prev_servo = pwm_level ? pwm_level : prev_servo;
  double v = w_true/1425.0 + ((t_ms/20)%2 ? 20e-6 : -20e-6);
  *raw=(int16_t)lround(v/(1.024/32768.0)); return true;}
float ads1115_raw_to_volts(int16_t r, ads1115_fsr_t f){(void)f;return (float)r*(f==ADS1115_FSR_1V024 ? 1.024f : 4.096f)/32768.0f;}

static int fails;
#define CHECK(c) do{ if(!(c)){printf("FAIL line %d: %s\n",__LINE__,#c);fails++;} }while(0)
static void script(void){
  loadcell_status_t s; loadcell_get_latest(&s);
  loadcell_stroke_t e; while(loadcell_get_stroke(&e,0)) printf("  E job %lu stroke %u w0 %.3f w1 %.3f delta %.3f n %d counted %u/%u\n",(unsigned long)e.job,e.stroke,(double)e.w0_g,(double)e.w1_g,(double)e.delta_g,e.n,e.counted,e.target);
  switch(t_ms){
  case 500: CHECK(s.servo_us==1000); break;               /* startup: hold LOAD */
  case 1000: CHECK(s.servo_us==0); CHECK(fabsf(s.mean_g)<0.05f); /* relaxed, tared */
             CHECK(fabsf(s.tare_g-400.0f)<0.3f); CHECK(loadcell_dispense(3)); break;
  case 1020: CHECK(!loadcell_dispense(1)); break;          /* busy */
  case 12000: printf("  t=12 s: %s counted %u strokes %u jobs %lu net %.3f g\n", lc_result_name(s.result), s.counted, s.strokes,(unsigned long)s.jobs_done,(double)s.mean_g);
              CHECK(s.result==LC_RES_DONE && s.counted==3 && seeds_dropped==3 && s.jobs_done==1);
              CHECK(fabsf(s.mean_g+1.05f)<0.05f);
              loadcell_tare(); break;
  case 13000: CHECK(fabsf(s.mean_g)<0.05f); loadcell_set_cal(0.0f, 1400.0f); break;
  case 13100: CHECK(s.tare_g==0.0f && s.g_per_v==1400.0f); loadcell_servo_manual(1500); break;
  case 13200: CHECK(s.servo_us==1500); loadcell_servo_manual(0); CHECK(loadcell_dispense(5)); break;
  case 13300: CHECK(s.state!=LC_DISP_IDLE); ads_fail=12; break;   /* I2C dies mid job */
  case 14000: printf("  ADS failure: %s fault %d jobs %lu errors %lu\n", lc_result_name(s.result), s.sensor_fault,(unsigned long)s.jobs_done,(unsigned long)s.ads_errors);
              CHECK(s.result==LC_RES_SENSOR && s.jobs_done==2 && s.ads_errors==12 && !s.sensor_fault); break;
  case 15000: CHECK(loadcell_run_strokes(2)); break;
  case 25000: printf("  strokes: %s counted %u strokes %u\n", lc_result_name(s.result), s.counted, s.strokes);
              CHECK(s.result==LC_RES_STROKES_DONE && s.strokes==2 && s.counted==2 && s.jobs_done==3); break;
  case 26000: CHECK(loadcell_dispense(10)); break;
  case 26500: loadcell_abort(); break;
  case 26600: CHECK(s.result==LC_RES_ABORTED && s.jobs_done==4 && s.state==LC_DISP_IDLE);
              w_true = 100.0; break;                       /* hopper lifted off: 0.07 V */
  case 27000: CHECK(!s.in_range); CHECK(loadcell_dispense(1)); break;
  case 28000: printf("  output below V_MIN: %s\n", lc_result_name(s.result));
              CHECK(s.result==LC_RES_SENSOR && s.jobs_done==5); break;
  }
}
int main(void){
  CHECK(loadcell_start(3));
  if(!setjmp(out)) task_fn(NULL);
  printf("%s\n", fails? "FAILED":"task harness ok"); return fails;
}
