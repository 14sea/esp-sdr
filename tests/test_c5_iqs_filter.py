"""Run the production stream command with analog-register and exit stubs."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

@unittest.skipUnless(shutil.which('cc'), 'Host C compiler unavailable')
class StreamFilter(unittest.TestCase):
    def test_filter_lifetime(self):
        main=Path(__file__).resolve().parents[1]/'main'
        text=(main/'diagnostics/c5_iqs.h').read_text()
        command=text[text.index('static bool c5iqs_command('):]
        text=(main/'families/c5_c6_c61/receiver.c').read_text()
        helpers=text[text.index('static void rx_analog_apply('):text.index('/* Required by the stock RF test archive;')]
        stub=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define RX_FILTER_REG 6
#define CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ 240
static int rx_analog_filter;
static unsigned regs[2],original[2],runs,writes,fail_warmup,outcome;
static unsigned frequency_mhz=5180,b2_stack[16];
static struct {unsigned ms,dec,bits,shift,status,units,late_max,frames,drops,stopped_by_host;
 unsigned long long pairs,elapsed_cycles;} c5q;
unsigned phy_chip_i2c_readReg(unsigned b,unsigned h,unsigned r){assert(b==0x67&&h==1);return regs[r-6];}
void phy_i2c_writeReg(unsigned b,unsigned h,unsigned r,unsigned v){assert(b==0x67&&h==1);regs[r-6]=v;writes++;}
static bool spectrum_acquire(unsigned n,unsigned r,const uint32_t **data,unsigned *elapsed){
 assert(regs[0]==original[0]&&regs[1]==original[1]);return !fail_warmup;}
static void reply(const char *s){}
static unsigned portSET_INTERRUPT_MASK_FROM_ISR(void){return 7;}
static void portCLEAR_INTERRUPT_MASK_FROM_ISR(unsigned x){assert(x==7);}
static void esp_hw_stack_guard_monitor_stop(void){}
static void esp_hw_stack_guard_monitor_start(void){}
static bool usb_serial_jtag_ll_rxfifo_data_available(void){return false;}
static void usb_serial_jtag_ll_read_rxfifo(uint8_t *v,unsigned n){assert(0);}
static void c5iqs_run(void){}
static void b2_call_on_stack(void *p,void (*run)(void)){
 for(unsigned i=0;i<2;i++){
  unsigned expected=rx_analog_filter<0?original[i]:(original[i]&~63u)|(unsigned)rx_analog_filter;
  assert(regs[i]==expected);
 }
 runs++;c5q.status=outcome;c5q.stopped_by_host=outcome==1;
}
'''
        check=r'''
int main(void){
 const int filters[]={-1,0,60};
 for(unsigned f=0;f<3;f++)for(outcome=0;outcome<=3;outcome++){
  rx_analog_filter=filters[f];original[0]=regs[0]=0xa5c3;original[1]=regs[1]=0x5aa1;
  unsigned before=runs;writes=0;fail_warmup=0;
  assert(c5iqs_command("C5IQS 50 3 64 8 9"));
  assert(runs==before+1&&regs[0]==original[0]&&regs[1]==original[1]);
  assert(writes==(filters[f]<0?0:4));
  writes=0;fail_warmup=1;
  assert(c5iqs_command("C5IQS 50 3 64 8 9"));
  assert(runs==before+1&&writes==0);fail_warmup=0;
 }
 return 0;
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            source=Path(tmp)/'test.c';binary=Path(tmp)/'test'
            source.write_text(stub+helpers+command+check)
            subprocess.run(['cc','-std=c11','-Werror=implicit-function-declaration',str(source),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)
