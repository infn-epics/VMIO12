#include "vmio12Core.h"

namespace vmio12 {

/* Z8536 registers */
enum {
    MICR = 0x00,          /* master interrupt control: bit 0 is the reset */
    MCCR = 0x01,          /* master configuration control */
    A_POLARITY = 0x22,    /* port A data path polarity, direction follows */
    B_POLARITY = 0x2a
};
const uint8_t MCCR_ENABLE_ABC = 0x94;

unsigned portOffset(unsigned port)
{
    return (port / 2) * CIO_STRIDE + (port % 2 ? CIO_B : CIO_A);
}

FlagWiring flagWiring(unsigned flag)
{
    FlagWiring w;
    unsigned half = flag / 3, n = flag % 3;
    w.inPort = half * 4;
    w.limitInBit = 2 * n;
    w.limitOutBit = 2 * n + 1;
    w.outPort = half * 4 + 1 + n;
    return w;
}

FlagCard::FlagCard(RegIO &io, unsigned flagMask, uint8_t polarity, bool writable,
                   double pulseTime, double moveTimeout)
    : io_(io), mask_(flagMask), polarity_(polarity), writable_(writable), online_(false),
      pulseTime_(pulseTime), moveTimeout_(moveTimeout), errors_(0)
{
    for (unsigned i = 0; i < NFLAGS; i++) {
        Flag &f = f_[i];
        f.w = flagWiring(i);
        f.out = f.outRbv = 0;
        f.limIn = f.limOut = f.target = f.pulsing = false;
        f.cmd = CmdIdle;
        f.pulseEnd = f.deadline = 0;
    }
}

bool FlagCard::fail()
{
    errors_++;
    online_ = false;
    return false;
}

bool FlagCard::writeReg(unsigned cio, uint8_t reg, uint8_t value)
{
    unsigned ctrl = cio * CIO_STRIDE + CIO_CTRL;
    return io_.write8(ctrl, reg) && io_.write8(ctrl, value);
}

bool FlagCard::readReg(unsigned cio, uint8_t reg, uint8_t &value)
{
    unsigned ctrl = cio * CIO_STRIDE + CIO_CTRL;
    return io_.write8(ctrl, reg) && io_.read8(ctrl, value);
}

bool FlagCard::init()
{
    uint8_t v;
    online_ = false;

    for (unsigned cio = 0; cio < NCIO; cio++) {
        unsigned ctrl = cio * CIO_STRIDE + CIO_CTRL;
        /* resets the CIO whatever the state of its register pointer:
         * read, 0, read, 0, 1 (reset), 0 (clear reset). Ports disabled. */
        if (!io_.read8(ctrl, v) || !io_.write8(ctrl, MICR) ||
            !io_.read8(ctrl, v) || !writeReg(cio, MICR, 1) ||
            !io_.write8(ctrl, 0))
            return fail();
    }

    bool in[NPORTS] = {false}, out[NPORTS] = {false};
    for (unsigned i = 0; i < NFLAGS; i++)
        if (exists(i)) in[f_[i].w.inPort] = out[f_[i].w.outPort] = true;

    for (unsigned port = 0; port < NPORTS; port++) {
        unsigned cio = port / 2, other = port ^ 1;
        if (!in[port] && !out[port] && !in[other] && !out[other])
            continue;                      /* unused CIO, stays disabled */
        uint8_t reg = port % 2 ? B_POLARITY : A_POLARITY;
        bool drive = out[port] && writable_;   /* read only: all inputs */
        uint8_t direction = drive ? 0x00 : 0xff;
        if (!writeReg(cio, reg, polarity_) ||
            !writeReg(cio, reg + 1, direction))
            return fail();
        if (drive && !io_.write8(portOffset(port), 0))
            return fail();
        if (!readReg(cio, reg, v) || v != polarity_ ||
            !readReg(cio, reg + 1, v) || v != direction)
            return fail();
    }
    /* enable the ports only when everything is set up: outputs start off */
    for (unsigned cio = 0; cio < NCIO; cio++) {
        unsigned a = 2 * cio, b = a + 1;
        if ((in[a] || out[a] || in[b] || out[b]) &&
            !writeReg(cio, MCCR, MCCR_ENABLE_ABC))
            return fail();
    }

    for (unsigned i = 0; i < NFLAGS; i++) {
        Flag &f = f_[i];
        f.out = f.outRbv = 0;
        f.pulsing = false;
        if (f.cmd == CmdMoving) f.cmd = CmdBusError;
    }
    online_ = true;
    return true;
}

bool FlagCard::writeOut(Flag &f, uint8_t value)
{
    if (!io_.write8(portOffset(f.w.outPort), value))
        return fail();
    f.out = value;
    return true;
}

Result FlagCard::move(unsigned flag, bool in, double now)
{
    if (!exists(flag)) return NoFlag;
    Flag &f = f_[flag];
    if (!writable_) return ReadOnly;
    if (!online_) return Offline;
    if (f.cmd == CmdMoving || f.pulsing) return Busy;

    uint8_t value = (f.out & ~SOLENOIDS) | (in ? SOL_IN : SOL_OUT);
    /* armed before the write: a write reported as failed is ended as well */
    f.target = in;
    f.pulsing = true;
    f.pulseEnd = now + pulseTime_;
    f.deadline = f.pulseEnd + moveTimeout_;
    f.cmd = CmdMoving;
    if (!writeOut(f, value)) {
        f.cmd = CmdBusError;
        return BusError;
    }
    return Ok;
}

Result FlagCard::lamp(unsigned flag, unsigned lamp, bool on)
{
    if (!exists(flag)) return NoFlag;
    Flag &f = f_[flag];
    uint8_t mask = lamp ? LAMP2 : LAMP1;
    if (!writable_) return ReadOnly;
    if (!online_) return Offline;
    return writeOut(f, on ? f.out | mask : f.out & ~mask) ? Ok : BusError;
}

void FlagCard::safe()
{
    for (unsigned i = 0; i < NFLAGS; i++) {
        Flag &f = f_[i];
        if (f.pulsing && writeOut(f, f.out & ~SOLENOIDS))
            f.pulsing = false;
    }
}

void FlagCard::step(double now)
{
    /* end the pulses first, also after a bus error, until the write works */
    for (unsigned i = 0; i < NFLAGS; i++) {
        Flag &f = f_[i];
        if (f.pulsing && now >= f.pulseEnd && writeOut(f, f.out & ~SOLENOIDS))
            f.pulsing = false;
    }

    if (online_) {
        uint8_t in[2] = {0, 0}, out[NFLAGS];
        bool ok = (!(mask_ & 007) || io_.read8(portOffset(0), in[0])) &&
                  (!(mask_ & 070) || io_.read8(portOffset(4), in[1]));
        for (unsigned i = 0; ok && i < NFLAGS; i++)
            if (exists(i)) ok = io_.read8(portOffset(f_[i].w.outPort), out[i]);
        if (!ok) fail();
        for (unsigned i = 0; ok && i < NFLAGS; i++) {
            if (!exists(i)) continue;
            Flag &f = f_[i];
            f.limIn = (in[i / 3] >> f.w.limitInBit) & 1;
            f.limOut = (in[i / 3] >> f.w.limitOutBit) & 1;
            f.outRbv = out[i];
        }
    }

    for (unsigned i = 0; i < NFLAGS; i++) {
        Flag &f = f_[i];
        if (f.cmd != CmdMoving) continue;
        if (!online_) f.cmd = CmdBusError;
        else if (f.pulsing) continue;
        else if (position(i) == (f.target ? PosIn : PosOut)) f.cmd = CmdDone;
        else if (now >= f.deadline) f.cmd = CmdTimeout;
    }
}

double FlagCard::nextEvent() const
{
    double t = -1;
    for (unsigned i = 0; i < NFLAGS; i++)
        if (f_[i].pulsing && (t < 0 || f_[i].pulseEnd < t)) t = f_[i].pulseEnd;
    return t;
}

Position FlagCard::position(unsigned flag) const
{
    const Flag &f = f_[flag];
    if (!online_ || !exists(flag)) return PosUnknown;
    if (f.limIn && f.limOut) return PosConflict;
    if (f.limIn) return PosIn;
    return f.limOut ? PosOut : PosBetween;
}

} // namespace vmio12
