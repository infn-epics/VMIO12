/*
 * Host test of vmio12Core with simulated Z8536s and flags:
 *   c++ -Wall -Wextra -o tests/test_core tests/test_core.cpp \
 *       vmio12Sup/vmio12Core.cpp && tests/test_core [DEVIL661.DBSta]
 * With the DCS static database the wiring of every FL1 record is checked too.
 */
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include "../vmio12Sup/vmio12Core.h"
using namespace vmio12;

#define CHECK(c) do { if (!(c)) { \
    printf("FAILED line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

/* Z8536: pointer state machine, reset, polarity, direction, port enable */
struct Cio {
    uint8_t reg[64], pins[2], data[2];
    int ptr;
    bool reset;
    Cio() : ptr(-1), reset(true) {
        memset(reg, 0, sizeof reg);
        pins[0] = pins[1] = 0xff;
        data[0] = data[1] = 0xa5;          /* unknown at power on */
    }
    void ctrlWrite(uint8_t v) {
        if (reset) { if (!(v & 1)) reset = false; ptr = -1; return; }
        if (ptr < 0) { ptr = v & 0x3f; return; }
        if (ptr == 0 && (v & 1)) { memset(reg, 0, sizeof reg); reset = true; }
        else reg[ptr] = v;
        ptr = -1;
    }
    uint8_t ctrlRead() {
        uint8_t v = reset ? 1 : ptr < 0 ? 0 : reg[ptr];
        ptr = -1;
        return v;
    }
    uint8_t pol(int b) const { return reg[b ? 0x2a : 0x22]; }
    /* electrical level of the pins, pulled up when not driven */
    uint8_t level(int b) const {
        uint8_t dir = reg[b ? 0x2b : 0x23];
        if (!(reg[1] & (b ? 0x80 : 0x04))) return 0xff;
        return (pins[b] & dir) | ((data[b] ^ pol(b)) & ~dir);
    }
};

struct Sim : RegIO {
    Cio c[4];
    bool dead;
    int writes, energised;
    Sim() : dead(false), writes(0), energised(0) {}
    bool read8(unsigned o, uint8_t &v) {
        if (dead) { v = 0xff; return false; }
        Cio &x = c[o / 0x40];
        switch (o % 0x40) {
        case 0x31: v = x.ctrlRead(); break;
        case 0x21: v = x.level(0) ^ x.pol(0); break;
        case 0x11: v = x.level(1) ^ x.pol(1); break;
        default: CHECK(!"bad offset");
        }
        return true;
    }
    bool write8(unsigned o, uint8_t v) {
        if (dead) return false;
        writes++;
        Cio &x = c[o / 0x40];
        switch (o % 0x40) {
        case 0x31: x.ctrlWrite(v); break;
        case 0x21: x.data[0] = v; break;
        case 0x11: x.data[1] = v; break;
        default: CHECK(!"bad offset");
        }
        /* a solenoid is energised when its pin is low (inverting driver) */
        for (int p = 0; p < 8; p++)
            if (p != 0 && p != 4 && (~c[p / 2].level(p % 2) & SOLENOIDS))
                energised++;
        return true;
    }
    /* closed switch = logical 1 = low level with inverting inputs */
    void limits(int flag, bool in, bool out) {
        FlagWiring w = flagWiring(flag);
        uint8_t &p = c[w.inPort / 2].pins[0];
        p |= (1 << w.limitInBit) | (1 << w.limitOutBit);
        if (in) p &= ~(1 << w.limitInBit);
        if (out) p &= ~(1 << w.limitOutBit);
    }
};

static void checkDatabase(const char *name)
{
    std::ifstream f(name);
    CHECK(f.good());
    std::string l, element;
    std::map<std::string, int> perBase;
    int flag = -1, rows = 0;
    bool fl1 = false;
    while (std::getline(f, l)) {
        while (!l.empty() && (l.back() == '\r' || l.back() == ' ')) l.pop_back();
        if (l.empty() || l[0] == '*' || l[0] == '@') continue;
        if (l[0] == '%') fl1 = l == "%FL1";
        if (!fl1) continue;
        if (l[0] == '#') { element = l.substr(1); flag = -1; }
        char sig[16], base[16];
        unsigned port, ch;
        if (sscanf(l.c_str(), "%15[^,],%15[^,],%u,%u", sig, base, &port, &ch) != 4)
            continue;
        if (flag < 0) {
            flag = perBase[base]++;
            printf("%s %s %d\n", element.c_str(), base, flag);
        }
        FlagWiring w = flagWiring(flag);
        std::string s = sig;
        unsigned p = w.outPort, bit = 99;
        if (s == "IEndRngI") { p = w.inPort; bit = w.limitInBit; }
        if (s == "IEndRngO") { p = w.inPort; bit = w.limitOutBit; }
        if (s == "OFlagaIn") bit = 0;
        if (s == "OFlagOut") bit = 1;
        if (s == "OLmp1 On") bit = 2;
        if (s == "OLmp2 On") bit = 3;
        CHECK(p == port && bit == ch);
        rows++;
    }
    printf("%d database rows agree with flagWiring()\n", rows);
    CHECK(rows == 26 * 6);
}

int main(int argc, char **argv)
{
    CHECK(portOffset(0) == 0x21 && portOffset(1) == 0x11);
    CHECK(portOffset(6) == 0xe1 && portOffset(7) == 0xd1);

    Sim s;
    FlagCard k(s, 077, 0xff, true, 0.5, 2.0);
    for (int i = 0; i < 6; i++) s.limits(i, false, true);
    CHECK(k.move(0, true, 0) == Offline);
    CHECK(k.init() && k.online());
    CHECK(s.energised == 0);                       /* no glitch during init */
    k.step(0);
    for (int i = 0; i < 6; i++)
        CHECK(k.position(i) == PosOut && k.outputs(i) == 0);

    /* insert flag 4: only its "in" solenoid, for 0.5 s, lamps untouched */
    CHECK(k.lamp(4, 1, true) == Ok);
    CHECK(k.move(4, true, 10) == Ok);
    CHECK(k.move(4, false, 10.1) == Busy);
    k.step(10.1);
    CHECK(k.outputs(4) == (SOL_IN | LAMP2) && k.nextEvent() == 10.5);
    for (int i = 0; i < 6; i++) if (i != 4) CHECK(k.outputs(i) == 0);
    s.limits(4, false, false); k.step(10.3);
    CHECK(k.position(4) == PosBetween && k.busy(4));
    s.limits(4, true, false); k.step(10.4);
    CHECK(k.busy(4));                              /* until the pulse ends */
    k.step(10.5);
    CHECK(k.command(4) == CmdDone && k.position(4) == PosIn);
    CHECK(k.outputs(4) == LAMP2 && k.nextEvent() < 0);

    /* retract, the flag is stuck */
    CHECK(k.move(4, false, 20) == Ok); k.step(20.1);
    CHECK(k.outputs(4) == (SOL_OUT | LAMP2));
    k.step(20.5); CHECK(k.busy(4) && k.outputs(4) == LAMP2);
    k.step(22.4); CHECK(k.busy(4));
    k.step(22.6); CHECK(k.command(4) == CmdTimeout);
    s.limits(4, true, true); k.step(22.7); CHECK(k.position(4) == PosConflict);

    /* the bus fails during a pulse: it is ended as soon as the bus is back */
    CHECK(k.move(1, true, 30) == Ok);
    s.dead = true; k.step(30.2);
    CHECK(!k.online() && k.command(1) == CmdBusError);
    CHECK(k.position(1) == PosUnknown);
    CHECK(!k.init() && k.nextEvent() > 0);         /* a failed init keeps it */
    k.step(30.6); CHECK(k.nextEvent() > 0);
    s.dead = false; k.step(30.7);
    CHECK(k.nextEvent() < 0 && !(s.c[1].data[0] & SOLENOIDS));
    CHECK(!k.online() && k.init());
    k.step(31); CHECK(k.online());

    /* safe() during a pulse */
    CHECK(k.move(5, true, 40) == Ok); k.safe(); k.step(40.1);
    CHECK(!(k.outputs(5) & SOLENOIDS));

    /* read only: set up, read, never drive */
    Sim r;
    FlagCard ro(r, 077, 0xff, false, 0.5, 2.0);
    r.limits(2, true, false);
    CHECK(ro.init());
    int writes = r.writes;
    CHECK(ro.move(2, false, 1) == ReadOnly && ro.lamp(2, 0, true) == ReadOnly);
    for (int c = 0; c < 4; c++)                    /* nothing is an output */
        CHECK(r.c[c].reg[0x23] == 0xff && r.c[c].reg[0x2b] == 0xff);
    ro.step(1);
    CHECK(ro.position(2) == PosIn && r.writes == writes && r.energised == 0);

    /* read only with the wrong polarity does not drive the valves either */
    Sim q;
    FlagCard wrong(q, 077, 0x00, false, 0.5, 2.0);
    CHECK(wrong.init() && q.energised == 0);

    /* carrier with three flags (5E00): the other CIOs are never enabled;
     * with five (EE00): port 7, sharing a CIO with port 6, is an input */
    Sim h;
    FlagCard three(h, 007, 0xff, true, 0.5, 2.0);
    CHECK(three.init() && three.move(3, true, 1) == NoFlag);
    three.step(1);
    CHECK(three.position(3) == PosUnknown && three.position(0) == PosBetween);
    CHECK(h.c[0].reg[1] == 0x94 && h.c[2].reg[1] == 0 && h.c[3].reg[1] == 0);
    Sim e;
    FlagCard five(e, 037, 0xff, true, 0.5, 2.0);
    CHECK(five.init() && e.c[3].reg[0x23] == 0 && e.c[3].reg[0x2b] == 0xff);

    /* no board */
    Sim d;
    d.dead = true;
    FlagCard nd(d, 077, 0xff, true, 0.5, 2.0);
    CHECK(!nd.init() && nd.errors() == 1);
    nd.step(1); CHECK(nd.position(0) == PosUnknown);

    if (argc > 1) checkDatabase(argv[1]);
    printf("all tests passed\n");
    return 0;
}
