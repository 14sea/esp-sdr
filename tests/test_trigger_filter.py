"""Exercise production trigger commands, including analog writes by BLE init."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


@unittest.skipUnless(shutil.which('cc'), 'Host C compiler unavailable')
class TriggerFilter(unittest.TestCase):
    def test_lifetime_and_exits(self):
        main = Path(__file__).resolve().parents[1] / 'main'
        text = (main / 'diagnostics/ring_probe.h').read_text()
        def function(name):
            start = text.index('static bool ' + name + '(')
            pos = text.index('{', start)
            depth = 1
            end = pos + 1
            while depth:
                depth += (text[end] == '{') - (text[end] == '}')
                end += 1
            return text[start:end]
        source = (main / 'families/c5_c6_c61/receiver.c').read_text()
        helpers = source[source.index('static void rx_analog_apply('):source.index('/* Required by the stock RF test archive;')]
        stub = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define BIT(n) (1u << (n))
#define RX_FILTER_REG 6
#define IQ_WORDS 16384
#define SRAM_OWNER_REG 0x60000000u
static uint32_t buffer[16384];
#define IQ_BUFFER buffer
static unsigned analog[2], original[2], writes, captures, active, failwarm, badinit, busy, event;
static int rx_analog_filter;
static uint32_t AA=0x8e89bed6;
static uint8_t rx_en_flag, ble_radio_rx_buffer[320];
static uint32_t addr[64], value[64];
static unsigned nr;
static int64_t ticks;
static bool ble_started;
static void check_active(void) {
 for(unsigned i=0;i<2;i++) {
  if(rx_analog_filter<0)assert(analog[i]==original[i]);
  else assert((analog[i]&63u)==(unsigned)rx_analog_filter);
 }
 active++;
}
static uint32_t readreg(uint32_t a){
 if(a==0x600a1550)return busy;
 if(a==0x600a1834)return badinit?0:((uint32_t)(uintptr_t)ble_radio_rx_buffer+3u)&0x1ffffu;
 if(a==0x600a151c)return AA<<8;
 if(a==0x600a1110&&ble_started&&event)return 1;
 for(unsigned i=0;i<nr;i++)if(addr[i]==a)return value[i];
 return 0;
}
static void writereg(uint32_t a,uint32_t v){
 if(a==0x600a9004&&(v&BIT(31)))check_active();
 if(a==0x600a9004&&(v&BIT(31)))v=(v&~BIT(18))|(event?BIT(18):0);
 if(a==0x600a1010)ble_started=false;
 unsigned i;for(i=0;i<nr;i++)if(addr[i]==a)break;
 if(i==nr){assert(nr<64);addr[nr++]=a;}value[i]=v;
}
#define REG_READ(a) readreg(a)
#define REG_WRITE(a,v) writereg(a,v)
unsigned phy_chip_i2c_readReg(unsigned b,unsigned h,unsigned r){return analog[r-6];}
void phy_i2c_writeReg(unsigned b,unsigned h,unsigned r,unsigned v){analog[r-6]=v;writes++;}
static bool spectrum_acquire(unsigned n,unsigned r,const uint32_t **d,unsigned *e){return !failwarm;}
static int64_t esp_timer_get_time(void){ticks+=100;return ticks;}
static void esp_rom_delay_us(unsigned x){ticks+=x;}
static unsigned portSET_INTERRUPT_MASK_FROM_ISR(void){return 7;}
static void portCLEAR_INTERRUPT_MASK_FROM_ISR(unsigned x){assert(x==7);}
static void reply(const char *s){}
static void burst_send_capture(unsigned n,unsigned x,unsigned t){
 assert(analog[0]==original[0]&&analog[1]==original[1]);captures++;
}
static void ble_clock_once(void){}
static void ble_apply_pokes(void){}
static void ble_rx_init(unsigned c,unsigned p){
 check_active();
 if(rx_analog_filter>=0){analog[0]=0x32;analog[1]=0x19;}
}
static void ble_rx_start(unsigned a,unsigned b){check_active();ble_started=true;}
static void adctrig(unsigned n,unsigned m,unsigned x,unsigned r,unsigned a,unsigned b,unsigned c,unsigned d,unsigned e){check_active();}
'''
        check = r'''
int main(void){
 bool (*commands[])(const char*)={ring_trig_command,ble_trig_command,ble_trig_command,ble_snap_command};
 const char *lines[]={"RINGTRIG 15 3 256 200 2","BLETRIG 0 37 12345678 3 256 2","BLETRIG 1 37 12345678 3 256 2","BLESNAP 37 12345678 3 256 2 0"};
 const int filters[]={-1,0,60};
 for(unsigned c=0;c<4;c++)for(unsigned f=0;f<3;f++)for(unsigned outcome=0;outcome<5;outcome++){
  rx_analog_filter=filters[f];original[0]=analog[0]=0xa5c3;original[1]=analog[1]=0x5aa1;
  AA=0x8e89bed6;nr=0;ticks=0;writes=0;captures=0;active=0;ble_started=false;
  failwarm=outcome==2;badinit=outcome==3;busy=outcome==4;event=outcome==0;
  assert(commands[c](lines[c]));
  assert(analog[0]==original[0]&&analog[1]==original[1]&&AA==0x8e89bed6);
  bool ran=!(failwarm||(c&& (badinit||busy)));
  assert(captures==(unsigned)ran);
  if(ran)assert(active>0);
  if(failwarm||(c&&busy)||filters[f]<0)assert(writes==0);
 }
 return 0;
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            src, binary = Path(tmp)/'check.c', Path(tmp)/'check'
            src.write_text(stub+helpers+'\n'.join(function(n) for n in ['ring_trig_command','ble_trig_command','ble_snap_command'])+check)
            subprocess.run(['cc','-std=c11','-Wno-pointer-to-int-cast','-Werror=implicit-function-declaration',str(src),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)
