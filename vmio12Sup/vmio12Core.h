/*
 * OR VMIO12 carrier (four Z8536 CIO, A16/D8) with VMIO16 (digital input) and
 * VMIO17 (digital output) modules, and the pneumatic flags wired to it.
 *
 * No EPICS dependencies: see tests/test_core.cpp.
 *
 * Register layout and sequences are those of the DAFNE DCS LabVIEW drivers
 * (3_hell/drivers/OR/VMIO12*.vi, VMIO16*.vi, VMIO17*.vi) and of the class FL1
 * (0_classes/FL1: initHWFL1, exeMOVE_FL1, exeLAMP_FL1, getuSw).
 */
#ifndef VMIO12CORE_H
#define VMIO12CORE_H

#include <stdint.h>

namespace vmio12 {

/* Bus access; false on a bus error. Offsets are from the A16 base address. */
class RegIO {
public:
    virtual ~RegIO() {}
    virtual bool read8(unsigned offset, uint8_t &value) = 0;
    virtual bool write8(unsigned offset, uint8_t value) = 0;
};

/* CIO n is at n * 0x40: data ports C 0x01, B 0x11, A 0x21, control 0x31 */
const unsigned CIO_STRIDE = 0x40;
const unsigned CIO_B = 0x11;
const unsigned CIO_A = 0x21;
const unsigned CIO_CTRL = 0x31;
const unsigned CARD_SIZE = 0x100;

const unsigned NPORTS = 8;   /* carrier connectors P3..P10 = port 0..7 */
const unsigned NCIO = 4;
const unsigned NFLAGS = 6;   /* flags on a carrier */

/* Offset of the data register of port 0..7: even ports are A, odd are B */
unsigned portOffset(unsigned port);

/*
 * Wiring of flag 0..5. Ports 0 and 4 are inputs (three flags each, two limit
 * switches per flag); each flag has an output port of its own.
 */
struct FlagWiring {
    unsigned inPort, limitInBit, limitOutBit;
    unsigned outPort;
};
FlagWiring flagWiring(unsigned flag);

/* bits of the output port of a flag */
enum OutputBit { SOL_IN = 0x01, SOL_OUT = 0x02, LAMP1 = 0x04, LAMP2 = 0x08 };
const uint8_t SOLENOIDS = SOL_IN | SOL_OUT;

enum Position { PosUnknown, PosOut, PosIn, PosBetween, PosConflict };
enum Command { CmdIdle, CmdMoving, CmdDone, CmdTimeout, CmdBusError };
enum Result { Ok, Busy, Offline, ReadOnly, BusError, NoFlag };

class FlagCard {
public:
    /*
     * flagMask: bit n set if flag n exists. Only the ports of these flags are
     * set up, nothing is driven on the other connectors.
     * polarity: Z8536 data path polarity of the ports, 0xff = inverting
     * writable: if false the output ports are set up as inputs, so that no
     * valve can be driven even if the polarity is wrong
     */
    FlagCard(RegIO &io, unsigned flagMask, uint8_t polarity, bool writable,
             double pulseTime, double moveTimeout);

    /* reset and set up the CIOs, all outputs off; false on error */
    bool init();

    /* call periodically, and at nextEvent(): ends pulses, reads the switches */
    void step(double now);
    /* earliest end of pulse, or a negative number if there is none */
    double nextEvent() const;

    Result move(unsigned flag, bool in, double now);
    Result lamp(unsigned flag, unsigned lamp, bool on);

    /* solenoids off (IOC exit) */
    void safe();

    bool exists(unsigned flag) const { return flag < NFLAGS && (mask_ >> flag & 1); }
    bool online() const { return online_; }
    unsigned errors() const { return errors_; }
    Position position(unsigned flag) const;
    bool limitIn(unsigned flag) const { return f_[flag].limIn; }
    bool limitOut(unsigned flag) const { return f_[flag].limOut; }
    bool busy(unsigned flag) const { return f_[flag].cmd == CmdMoving; }
    Command command(unsigned flag) const { return f_[flag].cmd; }
    /* output port as read back from the board */
    uint8_t outputs(unsigned flag) const { return f_[flag].outRbv; }

private:
    struct Flag {
        FlagWiring w;
        uint8_t out, outRbv;
        bool limIn, limOut, target, pulsing;
        Command cmd;
        double pulseEnd, deadline;
    };
    bool writeReg(unsigned cio, uint8_t reg, uint8_t value);
    bool readReg(unsigned cio, uint8_t reg, uint8_t &value);
    bool fail();
    bool writeOut(Flag &f, uint8_t value);

    RegIO &io_;
    unsigned mask_;
    uint8_t polarity_;
    bool writable_, online_;
    double pulseTime_, moveTimeout_;
    unsigned errors_;
    Flag f_[NFLAGS];
};

} // namespace vmio12
#endif
