#!/usr/bin/env python3
"""Run D/E port-table production and native Combo enumeration adaptation.

Native HAL init supplies the donor's physical buffer/clock fields with a zero
Combo bank for TC ports (the donor PortHAL::init switch). Native PHY enable is
a recording leaf. This proves dispatch and register-table propagation, not
electrical PHY startup, the donor's compensation algorithm or hardware output.
"""
from pathlib import Path
import re, subprocess, tempfile

root = Path(__file__).resolve().parents[1]
source = (root/'WhateverXe/kern_xe.cpp').read_text()
init = re.search(r'bool XE::wrapADLSPortInit\(.*?\n\}', source, re.S)[0]
enable = source[source.index('void XE::wrapTGLEnableCombo('):]
# Only the complete ADL-S branch is relevant here; TGL retains its own fixture.
enable = enable[:enable.index('\n\tconst bool absent')]+'\n}\n'
fixture = r'''
#include "kern_alderlake_s.hpp"
#include <cassert>
#include <cstdio>
#include <vector>
template<class T>T &at(void *p,unsigned n){return *reinterpret_cast<T *>(static_cast<uint8_t *>(p)+n);}
alignas(8) uint8_t ports[9][0x700]{},platform[0x1C0]{};
std::vector<unsigned> enabled;
bool initResult=true;
bool nativeInit(void *port,uint32_t *config){
 at<void*>(port,0x548)=config;
 at<uint32_t>(port,0x590)=0x64000+0x100*config[0];
 at<uint32_t>(port,0x64C)=config[0]?0x46100+4*config[0]:0;
 return initResult;
}
void nativeEnable(void *port){
 auto c=at<uint32_t*>(port,0x548);enabled.push_back(c[0]);
 if(c[0]>=5){
  assert(at<uint32_t>(port,0x5AC)==0x64C00+4*(c[0]-2));
  assert(at<uint32_t>(port,0x5B8)==(c[0]==5?0x16110CU:0x16B10CU));
  assert(at<uint32_t>(port,0x590)==0x64000+0x100*c[0]);
 }
}
void *lookup(uint32_t ddi){assert(ddi<9);return ports[ddi];}
struct IORegistryEntry {
 static IORegistryEntry *getRegistryRoot(){static IORegistryEntry r;return &r;}
 void setProperty(const char*,bool){}
};
struct XE {
 bool adlsDisplaySelected=true,adlsPortInitReady=true;
 AlderLakeS::Wiring adlsWiring;
 void *tglPlatformCopy=platform;
 uintptr_t orgADLSPortInit=reinterpret_cast<uintptr_t>(nativeInit);
 uintptr_t orgTGLEnableCombo=reinterpret_cast<uintptr_t>(nativeEnable);
 uintptr_t tglPortByDDI=reinterpret_cast<uintptr_t>(lookup);
 static bool wrapADLSPortInit(void*,uint32_t*);
 static void wrapTGLEnableCombo(void*);
} xe,*callbackXE=&xe;
#define FunctionCast(f,p) reinterpret_cast<decltype(&f)>(p)
PRODUCTION
int main(){
 for(unsigned target:{5U,6U}){
  xe.adlsWiring={};xe.adlsWiring.valid=true;xe.adlsWiring.hdmi=1U<<target;xe.adlsWiring.pin[target]=target+6;
  for(unsigned d=0;d<9;++d){
   auto c=reinterpret_cast<uint32_t*>(platform+0x20+24*d);
   uint32_t raw[]={d,d+6,2,0,0x800,0x202};memcpy(c,raw,sizeof(raw));
   memset(ports[d],0,sizeof(ports[d]));
   if(d==target)assert(XE::wrapADLSPortInit(ports[d],c));else nativeInit(ports[d],c);
  }
  enabled.clear();XE::wrapTGLEnableCombo(ports[0]);XE::wrapTGLEnableCombo(ports[1]);XE::wrapTGLEnableCombo(ports[2]);
  assert((enabled==std::vector<unsigned>{0,target}));
  // The final enumeration cannot dispatch a cloned or foreign port config.
  auto original=at<uint32_t*>(ports[target],0x548);uint32_t clone[6];memcpy(clone,original,sizeof(clone));
  at<void*>(ports[target],0x548)=clone;enabled.clear();XE::wrapTGLEnableCombo(ports[2]);assert(enabled.empty());
  at<void*>(ports[target],0x548)=original;
  at<uint32_t>(ports[target],0x5B8)^=0x1000;XE::wrapTGLEnableCombo(ports[2]);assert(enabled.empty());
  xe.adlsPortInitReady=false;XE::wrapTGLEnableCombo(ports[2]);assert(enabled.empty());xe.adlsPortInitReady=true;
 }
 puts("PASS production D/E port register initialization and final native enumeration dispatch; cloned/foreign/unready objects rejected");
}
'''.replace('PRODUCTION', init+'\n'+enable)
with tempfile.TemporaryDirectory(prefix='adls-extended-startup-') as temporary:
    directory=Path(temporary)
    (directory/'test.cpp').write_text(fixture)
    subprocess.run(['clang++','-std=c++17','-O1','-fsanitize=address,undefined',
                    '-I'+str(root/'WhateverXe'),str(directory/'test.cpp'),'-o',str(directory/'test')],check=True)
    subprocess.run([str(directory/'test')],check=True)
