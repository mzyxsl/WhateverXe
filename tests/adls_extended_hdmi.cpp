// Linux v6.12 ADL-S maps PHY D/E to DDI TC3/TC4. The donor's A
// clock-table entry is an operand template, not permission to write PHY A.
#include "kern_alderlake_s.hpp"
#include "kern_adls_clock.hpp"
#include "kern_xelp_probe.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>
struct IO {bool readable(uint32_t){assert(false);return false;} uint32_t read(uint32_t){assert(false);return 0;}};
int main() {
    for(unsigned ddi:{5U,6U}) {
        XELP::VBT::Ports fw;fw.status=XELP::VBT::Status::Valid;fw.present=0x60;
        fw.port[5]={0x68C6,9,4,0x30,0xC0,0};
        fw.port[6]={0x60D2,12,5,0,0xC0,0};
        // Exercise either physical HDMI route; its other record stays DP.
        if(ddi==5){fw.port[5]={0x60D2,3,4,0,0xC0,0};fw.port[6]={0x68C6,11,5,0x50,0xC0,0};}
        const auto stock=AlderLakeS::Wiring::fromFirmware(fw);
        assert(stock.valid && !stock.selected() && stock.excluded==0x60);
        const auto w=AlderLakeS::Wiring::fromFirmware(fw,true);
        assert(w.hdmi==(1U<<ddi) && !w.dp && w.excluded==(0x60U^(1U<<ddi)));
        assert(w.pin[ddi]==(ddi==5?11U:12U));
        alignas(8) uint8_t platform[0x1C0]{};platform[0x12]=9;
        for(unsigned d=0;d<9;++d){uint32_t c[]={d,d>=3?d+6:d+1,1,d>=3?1U:0U,0x400,0x201};memcpy(platform+0x20+24*d,c,sizeof(c));}
        assert(w.apply(platform,sizeof(platform)));
        auto c=reinterpret_cast<uint32_t *>(platform+0x20+24*ddi);
        assert(w.bound(platform,c) && c[0]==ddi && c[2]==2 && c[3]==0);
        XELP::ProbeConfig config;config.profile=XELP::identify(0x46928086,12);
        config.combo=w.selected();config.comboBackend=w.backend();config.excluded=w.excluded;
        XELP::ProbeBinding binding{1,2,reinterpret_cast<uintptr_t>(platform),config};IO io;
        assert(config.valid() && XELP::probeMode(io,binding,2,reinterpret_cast<uintptr_t>(c),c)==1);
        c[2]=1;c[4]=0x400;c[5]=0x201;assert(!XELP::probeMode(io,binding,2,reinterpret_cast<uintptr_t>(c),c));
        auto bad=fw;bad.port[ddi].capabilities=1;assert(!AlderLakeS::Wiring::fromFirmware(bad,true).hdmi);
        bad=fw;bad.port[ddi].ddc=0;assert(!AlderLakeS::Wiring::fromFirmware(bad,true).hdmi);

        const unsigned phy=ddi-2;XELPComboClock::Port p(phy);
        for(unsigned occupied=0;occupied<4;++occupied) {
            XELPComboClock::ClockSnapshot s;s.layout=XELPComboClock::Layout::ADLSExtended;
            s.mux[0]=0x01000C00;s.mux[1]=0x30;
            s.mux[0]&=~0x400U;s.mux[0]|=occupied;s.enable[occupied]=0xCC000000;
            XELPComboClock::ClockAllocation allocation;
            auto choice=allocation.choose(p,s,true);assert(choice.valid && choice.pll<3 && choice.pll!=occupied);
            allocation.binding[phy]=choice.pll+1;
            // A failed lock still owns this physical slot for later teardown.
            s.enable[choice.pll]=0x0C000000;
            auto stop=allocation.choose(p,s,false);assert(stop.valid && !stop.keepPLL && stop.pll==choice.pll);
            XELPComboClock::ClockTranslation tr{phy,choice.pll,true};
            assert(tr.reg(0x164280,0x6D209)==0x1642BC);
            XELPComboClock::PLL pll;assert(XELPComboClock::PLL::resolve(choice.pll,pll));
            assert(tr.reg(0x46010,0x6D03D)==pll.enable);
            assert(tr.reg(0x164284,0x6D973)==pll.cfg0);
            assert(tr.reg(0x164288,0x6D98A)==pll.cfg1);
            const uint32_t before=0xA5A50030,mask=(3U<<p.clockShift)|p.clockOff;
            const auto virtualRead=tr.readMux(0x1642BC,before,0x6D209);
            const auto after=tr.writeMux(tr.mux(virtualRead&~0x403U,0x6D77E),before,0x6D77E);
            assert((after&~mask)==(before&~mask) && !(after&p.clockOff));
            assert(((after>>p.clockShift)&3)==choice.pll);
            tr.enabling=false;
            auto off=tr.writeMux(tr.readMux(0x1642BC,after,0x6DCA8)|0x400,after,0x6DD00);
            assert(off==(after|p.clockOff));
            assert(tr.reg(0x164280,0x6BF80)==0x164280); // voltage helper stays physical
            assert(tr.readMux(0x1642BC,before,0x6BF80)==before);
        }
        XELPComboClock::ClockSnapshot full;full.layout=XELPComboClock::Layout::ADLSExtended;
        full.mux[0]=0x01000C00;full.mux[1]=0x30;
        full.enable[0]=full.enable[1]=full.enable[2]=0xCC000000;
        XELPComboClock::ClockAllocation allocation;assert(!allocation.choose(p,full,true).valid);
        assert(!allocation.choose(XELPComboClock::Port(5),full,true).valid);
    }
    puts("PASS experimental ADL-S D/E HDMI: default exclusion, physical probe binding, DP rejection, PLL ownership and bank-1-only mux writes");
}
