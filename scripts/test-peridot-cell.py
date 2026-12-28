#!/usr/bin/env python3
"""Exercise Peridot reset and WDS decisions from driver sources with a fake QMI peer and clock."""
from pathlib import Path
import subprocess
import tempfile

kit = Path(__file__).resolve().parents[1] / "kits/peridot"
m = (kit / "PeridotMpss.cpp").read_text()
b = (kit / "PeridotBaseband.cpp").read_text()

reset=b[b.index('struct Reset458 {'):b.index('struct BbBridgeState {')]
pulse=b[b.index('static void pulse458('):b.index('class AppleBasebandUserClient :')]
def cut(src,a,b):
 i=src.index(a);return src[i:src.index(b,i+len(a))]
code=r'''
#include <cstdint>
#include <cstdio>
#include <cassert>
#include <vector>
#include <mutex>
using thread_call_param_t=void*;
using IOReturn=int;
constexpr int kIOReturnSuccess=0,kMillisecondScale=1;
static uint64_t clockNs=1,due=0;
static unsigned seq=2,starts=0,binds=0,stops=0,down=0;
static std::vector<unsigned> msgs;
struct IOService { int count=1;void retain(){++count;}void release(){--count;}int messageClients(unsigned x){ msgs.push_back(x);return 0;} };
using IOLock=std::mutex;
void IOLockLock(IOLock* l){l->lock();} void IOLockUnlock(IOLock* l){l->unlock();}
uint64_t mach_absolute_time(){return clockNs;}
void absolutetime_to_nanoseconds(uint64_t t,uint64_t *p){*p=t;}
void clock_interval_to_deadline(unsigned n,int,uint64_t *p){*p=clockNs+n*1000000ull;}
void thread_call_enter_delayed(int,uint64_t n){due=n;}
void IOSleep(unsigned n){clockNs+=n*1000000ull;}
uint64_t nowNs(){return clockNs;}
unsigned peridot_dds_seq455(){return seq;}
void peridot_cellnet_link_down(){++down;}
void wr32le(uint8_t*,unsigned){}
#define logf(...) ((void)0)
'''+reset+r'''
struct BbBridgeState {
 IOLock *qmuxLock;IOService *pulseOwner458;Reset458 reset458;int pulse458;
 unsigned abResetActive,abResetMsgCnt,abResetSel0Cnt;void (*logFn)(const char*,...);
};
'''+pulse+cut(m,'constexpr uint64_t kSec457','struct MpssState {')+'''struct MpssState {
 View457 scan457;bool wdsPrepDone,wdsFound,wdsConnected,cellNetUp;
 unsigned wdsNode,wdsPort,wdsHandle,wdsIpv4,wdsMask,wdsGw,wdsDns1,wdsDns2;
 uint64_t cellDhcpNudgeNs;
'''+cut(m,'    unsigned requested454, verified454;', '    bool      wdsPrepDone;')+r'''
};
constexpr unsigned kPortWds=1,kWdsGetPktSrvcSt=34;
int sendQmiReq(MpssState*,unsigned,unsigned,unsigned,unsigned mid,const uint8_t*,unsigned,uint16_t* txn){*txn=123;if(mid==33)++stops;return 0;}
void bind454(MpssState*,unsigned){++binds;}
void sendWdsStartAttempt(MpssState *s,unsigned){++starts;s->startTxn454=91;s->startDeadline454=nowNs()+30*kSec457;}
'''+cut(m,'static unsigned current455','static void resetNas455')+cut(m,'static void disconnected454','static void bind454')+cut(m,'static void service454','static void startWdsDial')+r'''
// Exercise both legal worker orders using independent sessions. An expired
// reply must not cancel a drop, and the other path must not drop it twice.
static void checkDeadline(int delta, bool timerFirst) {
 MpssState s{};
 s.wdsConnected=s.cellNetUp=s.wdsPrepDone=s.wdsFound=true;
 auto &r=s.scan457.recovery;
 r.connectedAt=clockNs;
 unsigned before=down;
 dropInd458(&s,4);
 uint16_t txn=r.statusTxn;
 assert(txn && r.statusDue==clockNs+2*kSec457);
 dropInd458(&s,4);
 assert(r.duplicates==1 && r.statusTxn==txn);
 status458(&s,txn,false,2);
 status458(&s,txn,true,255);
 assert(r.statusTxn==txn && s.wdsConnected);
 clockNs=r.statusDue+delta;
 status458(&s,txn+1,true,2);
 assert(r.statusTxn==txn && s.wdsConnected);
 if (timerFirst) service454(&s);
 status458(&s,txn,true,2);
 service454(&s);
 status458(&s,txn,true,1);
 assert(!r.statusTxn);
 if (delta<0) {
    assert(s.wdsConnected && r.ignored==1 && !r.statusTimeouts && !r.drops && down==before);
 } else {
    assert(!s.wdsConnected && !r.ignored && r.statusTimeouts==1 && r.drops==1 && down==before+1);
    assert(s.wdsNextAttemptNs==clockNs+1500000000ull);
 }
}
int main(){
 IOLock lock;BbBridgeState bb{};bb.qmuxLock=&lock;bb.pulse458=1;IOService svc;
 auto dispatch=[&](){assert(due);clockNs=due;due=0;pulse458(&bb,nullptr);};
 for(unsigned i=0;i<118;i++){
  uint64_t t=1+i*737000000ull; if(due && due<=t)dispatch();clockNs=t;request458(&bb,&svc);
 }
 if(due)dispatch();
 assert(svc.count==1 && !bb.reset458.busy && bb.abResetActive==0 && bb.abResetSel0Cnt==118);
 assert(bb.abResetMsgCnt==44 && bb.reset458.joined==74 && bb.reset458.deferred==41 && msgs.size()==88);
 for(unsigned n=0;n<msgs.size();++n)assert(msgs[n]==0xe3ff8000u+(n%2));
 clockNs+=6*1000000000ull;request458(&bb,&svc);assert(!due && bb.abResetMsgCnt==45 && bb.reset458.burst==1);
 bb.pulse458=0;for(int i=0;i<3;++i)request458(&bb,&svc);assert(bb.reset458.fallback==1 && svc.count==1);
 puts("PASS 118 resets: 44 completed pairs, 74 joined, 41 deferred; ordering, quiet reset, fallback, retain balance");
 MpssState x{};auto &r=x.scan457.recovery;auto &w=x.scan457.sub[1];
 x.wdsFound=x.wdsPrepDone=x.cellNetUp=x.wdsConnected=true;x.active455=1;x.wdsHandle=100;
 x.seq455=x.scan457.epoch=seq;x.nTarget455=x.dds455=x.nBound455=2;x.dUntil455=x.nUntil455=clockNs+100*kSec457;
 x.nReg455=x.nPs455=2;r.connectedAt=clockNs;
 dropInd458(&x,6);assert(x.wdsConnected && !r.statusTxn);
 dropInd458(&x,4);assert(r.statusTxn);status458(&x,99,true,1);assert(x.wdsConnected && r.statusTxn);
 status458(&x,123,true,2);assert(x.wdsConnected && !r.statusTxn);
 dropInd458(&x,4);status458(&x,123,true,1);assert(!x.wdsConnected && down==1 && r.drops==1 && !x.nUntil455);
 x.requested454=x.verified454=2;x.wdsDialAttempt=7;x.wdsNextAttemptNs=clockNs+5*kSec457;
 auto next=x.wdsNextAttemptNs;dropInd458(&x,4);disconnected454(&x);assert(x.verified454==2 && x.wdsNextAttemptNs==next && x.wdsDialAttempt==7 && down==1);
 clockNs+=2*kSec457;x.nUntil455=clockNs+100*kSec457;w.bound=true;w.reg=2;w.ps=1;w.lte=2;
 auto fresh=[&](){for(int i=0;i<2;i++){w.stamp[i]=clockNs;w.issued458[i]=clockNs-1;}};fresh();
 service454(&x);assert(!starts && !binds && gate458(&x,2,clockNs)==0);
 x.nPs455=1;assert(gate458(&x,2,clockNs)==2);w.ps=2;assert(!gate458(&x,2,clockNs));w.ps=1;
 w.nr=3;w.lte=0;assert(!gate458(&x,2,clockNs));w.nr=2;
 w.issued458[1]=r.dropped;assert(!gate458(&x,2,clockNs));fresh();
 w.err[0]=1;assert(!gate458(&x,2,clockNs));w.err[0]=0;
 ++seq;assert(!gate458(&x,2,clockNs));--seq;
 ++x.scan457.epoch;assert(!gate458(&x,2,clockNs));--x.scan457.epoch;
 assert(!gate458(&x,1,clockNs) && !gate458(&x,0,clockNs));
 assert(!gate458(&x,2,clockNs+10*kSec457));service454(&x);assert(!starts && next==x.wdsNextAttemptNs);
 clockNs=next;service454(&x);assert(starts==1 && r.attempts==1);
 x.startTxn454=0;x.wdsNextAttemptNs=clockNs+2*kSec457;clockNs+=3*kSec457;fresh();service454(&x);assert(starts==1);
 clockNs+=13*kSec457;fresh();service454(&x);assert(starts==2 && r.attempts==2);
 x.startTxn454=0;x.wdsNextAttemptNs=clockNs+2*kSec457;clockNs+=16*kSec457;fresh();service454(&x);assert(starts==2);
 x.nReg455=1;service454(&x);assert(starts==3 && r.gate==1);
 x.startTxn454=0;x.active455=1;x.wdsHandle=88;x.wdsConnected=true;x.nReg455=2;r.attempts=0;service454(&x);assert(!stops);
 x.nReg455=1;service454(&x);assert(stops==1);service454(&x);assert(stops==1);
 puts("PASS duplicates, IPv6, late status, new bind, detached 2/2, stale/epoch, 15s backoff, cap=2, strict recovery, STOP isolation");
 for (int offset : {-1,0,1,250000000}) {
    checkDeadline(offset,false);
    checkDeadline(offset,true);
 }
 puts("PASS deadline -1ns/exact/+1ns/+250ms, RX first and timer first, invalid and duplicate replies, single teardown");
}
'''
with tempfile.TemporaryDirectory(prefix="peridot-cell-") as td:
    exe = Path(td) / "host"
    subprocess.run(["g++", "-x", "c++", "-std=c++17", "-Wall", "-Wextra",
                    "-Werror", "-O2", "-", "-o", exe], input=code, text=True, check=True)
    subprocess.run([exe], check=True)
