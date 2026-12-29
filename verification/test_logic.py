from pathlib import Path
import hashlib,re,subprocess,tempfile
here=Path(__file__).resolve().parent
src=here.parent/'firmware/src/main.c'
c=src.read_text(encoding='utf-8')
def fun(name):
 a=re.search(r'(?m)^static \w+ '+name+r'\([^\n;]*\) \{',c).start()
 return c[a:c.index('\n}',a)+2]+'\n'
t='#include <stdint.h>\n#include <stdio.h>\n#include <stdlib.h>\n'
t+='\n'.join(k for k in c.splitlines() if re.match(r'#define (FAN_|MQ2_|SERVO_|LDR_|RX_BUF|PIN_|GAS_LED|BUZZER_)',k))+'\n'
t+=c[c.index('typedef enum { MODE_AUTO'):c.index('static void poll_buttons_1ms(void);')]
t+="""
uint32_t GPIOB_BRR,GPIOB_BSRR,GPIOA_IDR,TIM4_CCR1,t_led,t_bz;
int led_p,bz_p;
void apply_outputs(void){}
void uart_puts(const char*x){}
void send_status(void){}
"""
for n in ['tri_next','light_out','fan_out','door_open','door_close','door_auto_update','servo_update','act_mode_or_mute','act_light_cycle','act_door_toggle']:t+=fun(n)
t+='void mq(uint32_t now, uint16_t raw){g_mq2_ao_raw=raw;\n'+c[c.index('        /* 2) MQ-2'):c.index('        /* 3) LDR')]+'}\n'
t+='void light(uint32_t now,uint16_t raw){g_ldr_raw=raw;\n'+c[c.index('                if (!g_ldr_valid)'):c.index('                if (!g_ldr_valid)')+c[c.index('                if (!g_ldr_valid)'):].index('\n            } else {')]+'}\n'
t+=r"""
int total=0;
#define check(x) do{ if(!(x)){printf("FAIL %s\n",#x);return 1;} printf("%02d PASS %s\n",++total,#x); }while(0)
void advance(int n){for(int j=0;j<n;j++){g_ms+=25;servo_update();}}
int main(void){
g_dht_ok=1;g_dht_t=29;g_dht_h=71;check(!fan_out());
g_dht_t=30;check(fan_out());
g_dht_t=29;g_dht_h=72;check(fan_out());
g_dht_h=41;check(!fan_out());
light(0,1800);check(!light_out());
light(200,2400);light(2000,2400);check(!light_out());
light(2200,2400);check(light_out());
light(2400,2100);check(light_out());
light(2600,1800);light(4600,1800);check(!light_out());
door_auto_update();advance(47);check(g_door_state==DOOR_OPENING);
advance(1);check(g_door_state==DOOR_OPEN && TIM4_CCR1==500);
act_door_toggle();g_dht_h=72;door_auto_update();advance(48);check(g_door_state==DOOR_CLOSED && TIM4_CCR1==1450);
g_dht_h=41;door_auto_update();advance(48);check(g_door_state==DOOR_OPEN);
g_fan_mode=MODE_OFF;mq(0,3000);mq(999,3000);check(!g_alarm);
mq(1000,3000);check(g_alarm && fan_out());
door_auto_update();advance(48);check(g_door_state==DOOR_CLOSED);
act_mode_or_mute(1010);mq(11009,2900);check(g_alarm && g_muted);
mq(11010,2900);check(g_alarm && !g_muted);
mq(12000,2800);mq(14999,2800);check(g_alarm);
mq(15000,2800);check(!g_alarm && !fan_out());
printf("%d checks passed\n",total);return 0;}
"""
with tempfile.TemporaryDirectory() as td:
 p=Path(td)/'test.c';exe=p.with_suffix('.exe')
 p.write_text(t,encoding='utf8')
 subprocess.run(['gcc','-std=c11','-O0',str(p),'-o',str(exe)],check=True)
 result=subprocess.check_output([str(exe)],text=True)
 log='Host simulation only. Physical I/O and UART stubbed.\nmain.c SHA256 '+hashlib.sha256(src.read_bytes()).hexdigest()+'\n'+result
 print(log)
 (here/'Kiem_thu_logic.txt').write_text(log,encoding='utf8')