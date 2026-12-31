from pathlib import Path
import tempfile,subprocess as sp, shutil,sys
work=tempfile.TemporaryDirectory(prefix='trace_suite_')
d=Path(work.name)
print(d,flush=True)
for f in ['ChassisTrace.c','ChassisTrace.h']:shutil.copy(Path('application')/f,d)
(d/'main.h').write_text('''typedef struct { uint32_t CTRL,CYCCNT; } Timer;
static Timer timer={1,0};
#define DWT (&timer)
#define TRACE_HOST 1
#define DWT_CTRL_CYCCNTENA_Msk 1
#define __DMB() ((void)0)
static uint32_t tick;
#define HAL_GetTick() tick
#define HAL_RCC_GetHCLKFreq() 168000000u
''')
(d/'CAN_receive.h').write_text('#define RC_CAN_TIMEOUT_MS 100u\n')
(d/'check.c').write_text(r'''#include "ChassisTrace.c"
#include <stdio.h>
#include <string.h>
#define H g_trace.head
static float t[4];
static int failures;
#define CHECK(x) do{if(!(x)){printf("FAIL line %d: %s\n",__LINE__,#x);failures++;}}while(0)
static void rc(unsigned mode){
#if defined(TRACE_V2)
static uint8_t seq;Trace_Rc(mode,1,++seq);
#else
Trace_Rc(mode);
#endif
}
static void edge(void){rc(2);rc(1);}
static void seal_next(void){
 if(H.state==SEALING){
   CHECK(!trace_enabled);
   tick++;timer.CYCCNT+=168000;Trace_Begin();
   CHECK(H.state==FINALIZING);
   timer.CYCCNT+=77;Trace_End(t);
   tick++;timer.CYCCNT+=168000;Trace_Begin();
   CHECK(g_trace.seal_period==168077&&g_trace.seal_work==77);
   CHECK(H.state==FROZEN&&H.final_period>=168000);
 }
}
static int sparse;
static void step(int rpm){
 tick++;timer.CYCCNT+=168000;Trace_Begin();if(!trace_active){Trace_End(t);seal_next();return;}
 if(!sparse||(sparse==1&&tick%9==0))Trace_Feedback(0);
 Trace_CopyBegin();Trace_CopyEnd();Trace_Targets(t);
 timer.CYCCNT+=10;Trace_Before(t[0],rpm);Trace_After(1,2);Trace_Before(t[0],rpm);Trace_After(3,4);
 trace_active->t_req=timer.CYCCNT+20;Trace_TxResult(timer.CYCCNT+50,1);Trace_End(t);seal_next();
}
static void start(int kind){if(H.state==POST){g_trace_request=3;step(0);}g_trace_request=4;step(0);g_trace_request=kind;step(900);}
int main(void){
 Trace_Init();
 for(int i=0;i<26000;i++){if(i%10==0)rc(2);step(900);}
 edge();step(800);for(int i=0;i<1098;i++){if(i%10==0)rc(1);step(200);}
 CHECK(H.state==POST);step(0);CHECK(H.state==FROZEN&&H.count==1200);
 CHECK(g_trace.rows[(H.next+100)%1200].flags&32);
 unsigned n=H.next;edge();step(500);CHECK(n==H.next);
 FILE*f=fopen("log.bin","wb");fwrite((void*)&g_trace,sizeof(g_trace),1,f);fclose(f);
 g_trace_request=1;step(0);CHECK(H.state==FROZEN);
 start(1);edge();step(300);CHECK(H.status&1);
 g_trace_request=3;step(0);CHECK(H.state==FROZEN&&H.count==2);
 start(1);tick+=60000;step(0);CHECK(H.state==FROZEN&&!H.trigger_kind);
 start(2);edge();step(500);CHECK(H.state==ARMED);step(499);CHECK(H.state==POST&&H.trigger_kind==2);
 start(2);edge();t[1]=200;step(400);t[1]=0;step(300);CHECK(H.state==ARMED);
 start(2);edge();step(800);tick+=150;rc(1);step(200);CHECK(H.state==ARMED);
 start(1);edge();step(800);g_trace_request=1;step(0);CHECK(H.state==POST&&H.count==3);
#ifdef TRACE_V2
 start(2);rc(2);Trace_Rc(1,0,0);rc(1);step(300);CHECK(H.state==ARMED);
 start(2);edge();step(900);rc(3);rc(1);step(200);CHECK(H.state==ARMED);
 start(2);edge();for(int i=0;i<4;i++)t[i]=500;step(500);for(int i=0;i<4;i++)t[i]=0;step(-499);CHECK(H.state==POST);
 start(2);edge();step(900);g_trace_request=2;step(900);CHECK(H.rejected==1);
 start(2);edge();step(900);for(int i=0;i<1600;i++){rc(1);step(900);}step(0);CHECK(H.state==ARMED);
 start(1);for(int i=0;i<1300;i++)step(800);edge();step(500);g_trace_request=3;step(0);f=fopen("early.bin","wb");fwrite((void*)&g_trace,sizeof(g_trace),1,f);fclose(f);
 start(2);edge();step(900);tick++;timer.CYCCNT+=168000;Trace_Begin();Trace_CopyBegin();Trace_Feedback(0);Trace_CopyEnd();Trace_Targets(t);Trace_Before(0,200);Trace_After(1,2);Trace_Tuner();Trace_TxResult(timer.CYCCNT,0);Trace_End(t);CHECK(H.state==ARMED&&H.tx_fail==1&&(g_trace.rows[2].flags&64));
 start(2);edge();Trace_Feedback(0);tick+=12;timer.CYCCNT+=2016000;Trace_Begin();Trace_CopyBegin();Trace_CopyEnd();Trace_Targets(t);Trace_Before(0,100);Trace_After(1,2);Trace_End(t);CHECK(H.state==ARMED);
 start(1);edge();step(0);g_trace_request=4;step(0);CHECK(H.state==POST);
#endif

 start(2);edge();for(int i=0;i<4;i++)t[i]=1000;step(900);tick+=25;for(int i=0;i<4;i++)t[i]=0;step(300);CHECK(H.state==ARMED);
 start(1);tick+=59999;edge();step(500);CHECK(H.state==POST);
 start(1);edge();step(900);for(int i=0;i<1098;i++)step(500);
 tick++;timer.CYCCNT+=168000;Trace_Begin();edge();Trace_CopyBegin();Trace_CopyEnd();Trace_Targets(t);Trace_Before(0,0);Trace_After(0,0);Trace_Before(0,0);Trace_After(0,0);trace_active->t_req=timer.CYCCNT;Trace_TxResult(timer.CYCCNT,1);Trace_End(t);seal_next();CHECK(H.state==FROZEN&&(H.status&8));

 start(1);tick+=60000;edge();step(500);CHECK(H.state==FROZEN&&H.freeze_reason==3);
 start(2);tick+=59999;edge();step(900);step(300);CHECK(H.state==POST&&H.trigger_kind==2);
 start(2);edge();step(900);Trace_BadRx(1,0);step(100);CHECK(H.state==ARMED&&H.bad_source[1]==1);
 start(1);Trace_Rc(2,1,255);tick+=60;Trace_Rc(1,1,0);Trace_Rc(1,1,0);Trace_Rc(1,1,4);
 drain();CHECK(H.rc_max_ms==60&&H.rc_short==1&&H.rc_repeat==1&&H.rc_seq_jump==1);
 Trace_IrqEnd(1,timer.CYCCNT-80);CHECK(H.irq_max[1]==80);
 start(2);edge();step(800);step(-350);CHECK(H.state==POST);
 g_trace_request=3;step(0);f=fopen("low.bin","wb");fwrite((void*)&g_trace,sizeof(g_trace),1,f);fclose(f);
 TraceImage saved;memcpy(&saved,(const void*)&g_trace,sizeof(saved));
 Trace_Feedback(0);edge();Trace_BadRx(0,1);step(900);CHECK(!memcmp(&saved,(const void*)&g_trace,sizeof(saved)));

 start(1);tick+=59998;edge();tick+=3;edge();step(0);
 CHECK(H.state==POST&&H.trigger_kind==1&&H.exit_rx_id==2&&H.deadline_skips==1&&(H.status&8));
 start(1);edge();g_trace_request=3;step(0);
 CHECK(H.state==FROZEN&&H.pending_id==2&&H.pending_count==1&&(H.status&64));
 f=fopen("pending.bin","wb");fwrite((void*)&g_trace,sizeof(g_trace),1,f);fclose(f);
 start(1);edge();edge();step(900);CHECK(H.exit_rx_id==2&&H.mode_count==4&&(H.status&8));
 start(1);for(int i=0;i<30;i++)rc(i%2?3:2);step(900);CHECK(H.rx_overflow==14);
 start(1);for(int i=0;i<20;i++){rc(i%2?3:2);step(900);}edge();step(500);
 g_trace_request=3;step(0);CHECK(H.mode_count==22);
 f=fopen("wrap.bin","wb");fwrite((void*)&g_trace,sizeof(g_trace),1,f);fclose(f);
 start(2);edge();step(900);tick+=60;rc(1);step(300);CHECK(H.trigger_kind==2&&H.rc_short==1);
 start(2);edge();step(900);rc(3);edge();step(800);step(300);CHECK(H.trigger_kind==2&&H.exit_rx_id==5);

 start(2);edge();edge();step(850);step(400);CHECK(H.state==POST&&H.exit_rx_id==4);
 start(2);for(int i=0;i<17;i++)rc(3);step(900);edge();step(800);step(400);
 CHECK(H.state==POST&&H.rx_overflow==1&&H.overflow_resets==1&&H.first_overflow_ms);
 CHECK(H.exit_wait==168000&&H.queue_wait_max>=H.exit_wait);
 for(int q=0;q<5;q++){
    start(1);for(int i=0;i<100;i++){if(i%10==0)rc(2);step(900);}
    edge();if(q==1)rc(2);
    for(int i=0;i<1100;i++){
        if(q!=0&&i%10==0)rc(q==1?2:1);
        if(q==2&&i==40)Trace_Rc(1,0,0);
        if(q==3&&i==40)t[2]=300;
        if(q==4&&i==40){timer.CYCCNT+=336000;tick+=2;}
        step(200);t[2]=0;
    }
    CHECK(H.state==FROZEN);
    if(q==0)CHECK(H.age_freeze>=1100&&H.timeout_count==1&&H.timeout_ms>=1000);
    if(q==1)CHECK(H.mode_change_id&&H.last_mode==2);
    if(q==2)CHECK(H.motion_id);
    if(q==3)CHECK(H.target_restart);
    const char* names[]={"silent.bin","spin.bin","stick.bin","restart.bin","longperiod.bin"};
    f=fopen(names[q],"wb");fwrite((void*)&g_trace,sizeof(g_trace),1,f);fclose(f);
 }
 start(1);edge();step(100);
 g_trace_request=3;tick++;timer.CYCCNT+=168000;Trace_Begin();CHECK(H.state==SEALING);
 timer.CYCCNT+=600;Trace_End(t);seal_next();CHECK(H.final_work==600&&H.final_period==168600);

 tick=0xfffffff0u;timer.CYCCNT=0xfffffff0u;start(1);edge();
 for(int i=0;i<120;i++){if(i%10==0)rc(1);step(800);}
 CHECK(H.state==POST&&!H.timeout_count&&H.age_max<30);
 g_trace_request=3;step(0);CHECK(H.state==FROZEN);
 uint32_t beat=g_trace_heartbeat;step(0);CHECK(g_trace_heartbeat==beat+1);
 start(1);edge();uint32_t rc_time=tick;step(800);
 tick+=100;step(200);CHECK(H.timeout_count==1);
 tick+=30;uint32_t gap_ms=tick-rc_time;rc(1);step(100);CHECK(gap_ms==132&&H.timeout_count==1&&H.timeout_ms==gap_ms-100);
 tick+=100;step(200);CHECK(H.timeout_count==2);
 start(1);tick+=60000;step(0);CHECK(H.freeze_reason==3&&H.final_period>=168000);
 f=fopen("timeout.bin","wb");fwrite((void*)&g_trace,sizeof(g_trace),1,f);fclose(f);
 for(int q=0;q<8;q++){
    start(1);sparse=q==1;
    for(int i=0;i<200;i++){if(i%10==0)rc(2);step(q==0?0:(q==6?-900:900));}
    edge();
    for(int i=0;i<1100;i++){
        if(i%10==0)rc(1);
        int rpm=i<150?900:0;
        if(q==0)rpm=0;
        if(q==3)rpm=900;
        if(q==4&&i>=150&&i<190)rpm=-180;
        if(q==5)rpm=i<1090?900:0;
        if(q==6)rpm=i<150?-900:(i<190?180:0);
        if(q==7)sparse=(i>=135&&i<165);
        step(rpm);
    }
    const char* names[]={"no_spin","sparse","stopped","never_stop","reverse","short_tail","negative","localgap"};
    f=fopen(names[q],"wb");fwrite((void*)&g_trace,sizeof(g_trace),1,f);fclose(f);
    sparse=0;
 }
 start(1);edge();step(800);tick+=8;timer.CYCCNT+=1344000;g_trace_request=3;step(0);
 CHECK(H.period_before_freeze>=1512000&&H.max_period==H.period_before_freeze&&H.period_long==1);
 start(1);tick+=60000;timer.CYCCNT+=1512000;step(0);
 CHECK(H.period_before_freeze>=1512000&&H.max_period==H.period_before_freeze&&H.period_long==1&&H.freeze_reason==3);

 for(int q=0;q<5;q++){
   start(1);
   for(int i=0;i<200;i++){if(i%10==0)rc(2);step(900);}
   edge();
   for(int i=0;i<1100;i++){
     if(i%10==0)rc(1);
     int rpm=i<100?900:0;
     if(q==0&&i>=160&&i<=175)rpm=(i%2==0)?-180:0;
     if(q==1&&i>=110&&i<=118)rpm=-180;
     if(q==2&&i>=200&&i<=230)rpm=300;
     for(int j=0;j<4;j++)t[j]=(q==3&&i<40)?900:0;
     if(q==4&&((i>=110&&i<=125)||(i>=202&&i<=206)))rpm=-200;
     sparse=(q==0&&i>=145&&i<=190&&i%2)?2:0;
     step(rpm);
   }
   const char* names[]={"blind","brief","rebound","latezero","twice"};
   f=fopen(names[q],"wb");fwrite((void*)&g_trace,sizeof(g_trace),1,f);fclose(f);
 }
 start(1);edge();tick++;timer.CYCCNT+=168000;Trace_Begin();Trace_Targets(t);
 tick+=13;timer.CYCCNT+=2184000;Trace_End(t);
 CHECK(H.zero_elapsed==168000&&!(H.trial_flags&TARGET_LATE));

 for(int q=0;q<11;q++){
   start(1);if(q==5||q==6){rc(2);for(int j=0;j<140;j++)step(900);}for(int i=0;i<(q==6?60:200);i++){if(i%10==0)rc(2);step(900);}
   edge();
   for(int i=0;i<1100;i++){
     if(i%10==0)rc(1);
     int rpm=i<100?900:0;
     if(q==0&&i==180)rpm=-180;
     if(q==1&&i==1099)rpm=-180;
     if(q==2&&((i>=200&&i<215)||(i>=225&&i<240)))rpm=300;
     if(q==3&&i>=170&&i<180)rpm=-180;
     if(q==4&&i==175)rpm=51;
     if(q==9&&i>=200&&i<212)rpm=i==200?81:60;
     if(q==10&&i>=1094)rpm=200;
     if(q==7&&i>=1090)rpm=-160;
     if(q==8&&i>=180&&i<186)rpm=-160;
     sparse=(q==3&&(i==169||i==180))?2:0;
     step(rpm);
   }
   sparse=0;
   const char* names[]={"singlepulse","lastpulse","doublemove","edgegap","noise","oldgap","recentgap","tailreverse","shortpulse","blip","tailmove"};
   f=fopen(names[q],"wb");fwrite((void*)&g_trace,sizeof(g_trace),1,f);fclose(f);
 }
 printf("failures=%d\n",failures);return failures!=0;
}''')
gcc=shutil.which('gcc')
if not gcc: raise SystemExit('gcc required on PATH')
sp.run([gcc,'-std=c11','-Wall','-O2','check.c','-o','check.exe'],cwd=d,check=True)
sp.run([d/'check.exe'],cwd=d,check=True)
import csv
import struct
a=0x20008e04
def record(k, addr, payload=b''):
    body=struct.pack('>BHB',len(payload),addr,k)+payload
    return ':'+(body+bytes([-sum(body)&255])).hex()+'\n'
def emit(name,b):
    lines=[]
    for i in range(0,len(b),4):
        addr=a+i
        if not i or not addr&65535:
            lines.append(record(4,0,struct.pack('>H',addr>>16)))
        lines.append(record(0,addr&65535,b[i:i+4]))
    (d/(name+'.hex')).write_text(''.join(lines)+record(1,0))
def parse(name,ok,second=None):
    args=[sys.executable,str(Path('tools/parse_trace.py').resolve()),name+'.hex',hex(a),name+'.csv']
    if second: args.append(second+'.hex')
    p=sp.run(args,cwd=d,capture_output=True,text=True)
    print(name,p.returncode,p.stderr[:120])
    expected={"baseline":"A","low":"C","pending":"C","early":"C","wrap":"C","single":"B"}
    expected.update(dict(timeout="C",silent="C",spin="A",stick="B",restart="A",longperiod="B"))
    if name in expected:assert "quality "+expected[name] in p.stdout,p.stdout
    assert (p.returncode==0)==ok and 'Traceback' not in p.stderr
b=bytearray((d/'log.bin').read_bytes())
emit('second',b)
emit('baseline',b)
parse('baseline',True,'second')
with open(d/'baseline.csv') as f: rows=list(csv.DictReader(f))
assert len(rows)==1200 and [i for i,r in enumerate(rows) if int(r['flags'])&32]==[100] and rows[-1]['cycle']=='27100'
for name in ['low','early','pending','wrap']:
    emit(name,(d/(name+'.bin')).read_bytes())
    parse(name,True)
emit('single',b);parse('single',True)
emit('short',b[:-1])
parse('short',False)
for name,offset,value in [('post',28,2),('mark',48,0),('badtime',576+16,0),('wrongversion',4,2),('badindex',24,0),('clock',36,84000000),('kind',48,2),('overlap',592,(struct.unpack_from('<I',b,580)[0]+250000)&0xffffffff)]:
    x=b.copy();x[offset:offset+4]=value.to_bytes(4,'little');emit(name,x);parse(name,False)
emit('mismatch',b)
parse('mismatch',False,'clock')
(d/'checksum.hex').write_text((d/'baseline.hex').read_text().replace(':02000004',':02000005',1))
parse('checksum',False)
import zlib
def seal(x):
    tmp=x[:544]
    tmp[28:32]=tmp[252:256]=bytes(4)
    struct.pack_into("<I",x,252,zlib.crc32(tmp))
for name,offset,value in [('txfail',80,99000),('timeorigin',64,1234),('badflags',60,0x80000000),('rpmchange',576+28,0),('badcrc',252,1),('event',256,0x12345678)]:
    x=b.copy();x[offset:offset+4]=value.to_bytes(4,'little')
    if name in ('txfail','timeorigin','badflags'):seal(x)
    emit(name,x);emit(name+'copy',x);parse(name,False,name+'copy')
x=bytearray((d/'low.bin').read_bytes());x[80]=1;seal(x);emit('txmismatch',x);parse('txmismatch',False)
for n in ("timeout","silent","spin","stick","restart","longperiod"):
    image=(d/(n+".bin")).read_bytes()
    emit(n,image);emit(n+"2",image);parse(n,True,n+"2")
    if n in ("spin","stick","restart"):
        import json
        assert json.loads((d/(n+".json")).read_text())["trial_validity"]=="invalid"
x=b.copy()
struct.pack_into("<I",x,60584,504000)
struct.pack_into("<I",x,60596,zlib.crc32(x[60576:60596]))
emit("slowseal",x);emit("slowseal2",x);parse("slowseal",True,"slowseal2")
result=json.loads((d/"slowseal.json").read_text())
assert result["quality"]=="B" and result["timing"]["peak_period_us"]==3000
for n,pos in [("ordinal",60588),("seal",60576),("tail",548),("extra",456)]:
    x=b.copy();x[pos]^=1;emit(n,x);parse(n,False)
import json
for n,g,outcome in [("sparse","C","insufficient_evidence"),("localgap","C","insufficient_evidence"),
                    ("no_spin","A","initial_speed_low"),("stopped","A","settled"),
                    ("reverse","A","reverse"),("negative","A","reverse"),
                    ("short_tail","A","window_short"),("never_stop","A","continued_rotation")]:
    image=(d/n).read_bytes()
    emit(n,image);emit(n+"2",image);parse(n,True,n+"2")
    result=json.loads((d/(n+".json")).read_text())
    print(n,result["quality"],result["trial"]["outcome"],result["feedback"]["fresh"])
    assert result["quality"]==g and result["trial"]["outcome"]==outcome
    if n in ("reverse","negative"):assert result["trial"]["peak_reverse_rpm"]==180
    if n=="never_stop":assert result["trial"]["settled_ms"] is None
    if n=="no_spin":assert not result["trial"]["quantitative"]
errors=[]
for n in ("blind","brief","rebound","latezero","twice"):
    raw=(d/n).read_bytes()
    emit(n,raw);emit(n+"2",raw);parse(n,True,n+"2")
    rep=json.loads((d/(n+".json")).read_text())
    t=rep["trial"]
    if not dict(blind=rep["quality"]!="A" and not t["quantitative"],
                brief=t["outcome"]=="reverse_uncertain" and t["reverse_events"][0]["duration_lower_ms"]<10<t["reverse_events"][0]["duration_upper_ms"],
                rebound=t["outcome"]=="rebound" and t.get("rebound_count")==1,
                latezero=rep["quality"]=="A" and rep.get("trial_validity")=="invalid" and t.get("target_zero_ms",0)>40,
                twice=t.get("reverse_count")==2 and t.get("reverse_angle_deg",0)>0)[n]:
        errors.append(n)
for n in ("singlepulse","lastpulse","doublemove","edgegap","noise","oldgap","recentgap","tailreverse","shortpulse","blip","tailmove"):
    raw=(d/n).read_bytes()
    emit(n,raw);emit(n+"2",raw);parse(n,True,n+"2")
    rep=json.loads((d/(n+".json")).read_text())
    t=rep["trial"]
    assert len(rep["exports"])==2 and not rep["independent_reads_verified"]
    print(n,rep["quality"],t["outcome"],t["quantitative"])
    if not dict(singlepulse=t["outcome"]=="single_sample_reverse" and t["reverse_duration_ms"] is None and t["reverse_angle_deg"] is None,
                lastpulse=t.get("event_truncated") and not t["quantitative"],
                doublemove=t["rebound_count"]==2,
                edgegap=t["outcome"]=="reverse_uncertain" and rep["quality"]!="A" and not t["quantitative"],
                noise=t["rebound_count"]==0 and t["outcome"]=="settled",
                oldgap=rep["quality"]=="A" and t["validity"]=="valid",
                recentgap=rep["quality"]=="C" and t["validity"]=="invalid",
                tailreverse=t["outcome"]=="reverse_unfinished" and not t["quantitative"],
                blip=t["rebound_count"]==0,
                tailmove=t["outcome"]=="rebound_unfinished" and not t["quantitative"],
                shortpulse=t["outcome"]=="reverse_pulse" and t["quantitative"])[n]:
        errors.append(n)
assert not errors,errors
work.cleanup()
