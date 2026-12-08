/*
 * asyn port driver for the pneumatic flags on an OR VMIO12 carrier: one port
 * per carrier, asyn address = flag 0..5. The logic is in vmio12Core.
 */
#include <string.h>

#include <devLib.h>
#include <epicsEvent.h>
#include <epicsExit.h>
#include <epicsExport.h>
#include <epicsMutex.h>
#include <epicsThread.h>
#include <epicsTime.h>
#include <errlog.h>
#include <iocsh.h>
#include <asynPortDriver.h>

#include "vmio12Core.h"

using namespace vmio12;

static const double POLL_PERIOD = 0.1;    /* s */
static const double RETRY_PERIOD = 5.0;   /* s, setup of an offline carrier */

static double now()
{
    return epicsMonotonicGet() * 1e-9;
}

/* D8 access with bus error detection (on a PC a bus error reads as 0xff) */
class VmeIO : public RegIO {
public:
    VmeIO() : base_(0) {}
    bool map(const char *name, size_t address)
    {
        volatile void *p;
        if (devRegisterAddress(name, atVMEA16, address, CARD_SIZE, &p) != 0)
            return false;
        base_ = (volatile char *)p;
        return true;
    }
    virtual bool read8(unsigned offset, uint8_t &value)
    {
        epicsGuard<epicsMutex> g(bus());
        return base_ && devReadProbe(1, base_ + offset, &value) == 0;
    }
    virtual bool write8(unsigned offset, uint8_t value)
    {
        epicsGuard<epicsMutex> g(bus());
        return base_ && devWriteProbe(1, base_ + offset, &value) == 0;
    }
private:
    /* the bus error log of the bridge is shared by all the carriers */
    static epicsMutex &bus() { static epicsMutex *m = new epicsMutex; return *m; }
    volatile char *base_;
};

class Vmio12Flags : public asynPortDriver {
public:
    Vmio12Flags(const char *port, size_t address, unsigned mask, int polarity,
                bool writable, double pulse, double timeout);
    virtual asynStatus writeInt32(asynUser *pasynUser, epicsInt32 value);
    virtual void report(FILE *fp, int details);
    void run();
    void stop();
private:
    void publish();
    VmeIO io_;
    FlagCard card_;
    size_t address_;
    bool stopped_, wasOnline_;
    epicsEvent wake_;
    int move_, lamp_[2], lampRbv_[2], position_, limitIn_, limitOut_;
    int solIn_, solOut_, busy_, command_, online_, errors_, writable_;
};

static void runC(void *p) { ((Vmio12Flags *)p)->run(); }
static void stopC(void *p) { ((Vmio12Flags *)p)->stop(); }

Vmio12Flags::Vmio12Flags(const char *port, size_t address, unsigned mask,
                         int polarity, bool writable, double pulse, double timeout)
    : asynPortDriver(port, NFLAGS, asynInt32Mask | asynDrvUserMask, asynInt32Mask,
                     ASYN_MULTIDEVICE, 1, 0, 0),
      card_(io_, mask, (uint8_t)polarity, writable, pulse, timeout),
      address_(address), stopped_(false), wasOnline_(true)
{
    createParam("MOVE", asynParamInt32, &move_);
    createParam("LAMP1", asynParamInt32, &lamp_[0]);
    createParam("LAMP2", asynParamInt32, &lamp_[1]);
    createParam("LAMP1_RBV", asynParamInt32, &lampRbv_[0]);
    createParam("LAMP2_RBV", asynParamInt32, &lampRbv_[1]);
    createParam("POSITION", asynParamInt32, &position_);
    createParam("LIMIT_IN", asynParamInt32, &limitIn_);
    createParam("LIMIT_OUT", asynParamInt32, &limitOut_);
    createParam("SOL_IN", asynParamInt32, &solIn_);
    createParam("SOL_OUT", asynParamInt32, &solOut_);
    createParam("BUSY", asynParamInt32, &busy_);
    createParam("COMMAND", asynParamInt32, &command_);
    createParam("ONLINE", asynParamInt32, &online_);
    createParam("ERRORS", asynParamInt32, &errors_);
    createParam("WRITABLE", asynParamInt32, &writable_);
    setIntegerParam(writable_, writable);

    if (!io_.map(portName, address))
        errlogPrintf("%s: cannot map A16 0x%04x\n", portName, (unsigned)address);
    epicsAtExit(stopC, this);
    epicsThreadCreate(portName, epicsThreadPriorityHigh,
                      epicsThreadGetStackSize(epicsThreadStackMedium), runC, this);
}

void Vmio12Flags::run()
{
    double retry = 0;
    lock();
    while (!stopped_) {
        double t = now();
        card_.step(t);
        if (!card_.online() && t >= retry) {
            if (card_.init()) card_.step(t);
            retry = t + RETRY_PERIOD;
        }
        publish();
        double wait = POLL_PERIOD, next = card_.nextEvent();
        if (next >= 0 && next - t < wait)
            wait = next > t ? next - t : 0.01;
        unlock();
        wake_.wait(wait);
        lock();
    }
    unlock();
}

void Vmio12Flags::stop()
{
    lock();
    stopped_ = true;
    card_.safe();
    unlock();
    wake_.signal();
}

void Vmio12Flags::publish()
{
    bool online = card_.online();
    if (online != wasOnline_)
        errlogPrintf("%s: VMIO12 at A16 0x%04x %s\n", portName, (unsigned)address_,
                     online ? "online" : "OFFLINE (bus error or setup not read back)");
    wasOnline_ = online;
    setIntegerParam(0, online_, online);
    setIntegerParam(0, errors_, card_.errors());

    for (unsigned i = 0; i < NFLAGS; i++) {
        if (!card_.exists(i)) continue;
        uint8_t out = card_.outputs(i);
        Position pos = card_.position(i);
        setIntegerParam(i, position_, pos);
        setIntegerParam(i, busy_, card_.busy(i));
        setIntegerParam(i, command_, card_.command(i));
        setIntegerParam(i, limitIn_, card_.limitIn(i));
        setIntegerParam(i, limitOut_, card_.limitOut(i));
        setIntegerParam(i, solIn_, (out & SOL_IN) != 0);
        setIntegerParam(i, solOut_, (out & SOL_OUT) != 0);
        setIntegerParam(i, lampRbv_[0], (out & LAMP1) != 0);
        setIntegerParam(i, lampRbv_[1], (out & LAMP2) != 0);
        /* the setpoints follow the hardware when nothing is in progress */
        if (online) {
            setIntegerParam(i, lamp_[0], (out & LAMP1) != 0);
            setIntegerParam(i, lamp_[1], (out & LAMP2) != 0);
            if (!card_.busy(i) && (pos == PosIn || pos == PosOut))
                setIntegerParam(i, move_, pos == PosIn);
        }
        asynStatus s = online ? asynSuccess : asynDisconnected;
        int inputs[] = {limitIn_, limitOut_, solIn_, solOut_, lampRbv_[0], lampRbv_[1]};
        for (unsigned k = 0; k < sizeof inputs / sizeof inputs[0]; k++)
            setParamStatus(i, inputs[k], s);
        callParamCallbacks(i);
    }
    if (!card_.exists(0)) callParamCallbacks(0);
}

asynStatus Vmio12Flags::writeInt32(asynUser *pasynUser, epicsInt32 value)
{
    static const char *const text[] = {"ok", "flag is moving", "carrier offline",
                                       "read only", "VME bus error", "no such flag"};
    int addr = 0, function = pasynUser->reason;
    getAddress(pasynUser, &addr);
    Result r;
    if (function == move_) r = card_.move(addr, value != 0, now());
    else if (function == lamp_[0]) r = card_.lamp(addr, 0, value != 0);
    else if (function == lamp_[1]) r = card_.lamp(addr, 1, value != 0);
    else return asynPortDriver::writeInt32(pasynUser, value);

    wake_.signal();
    if (r != Ok) {
        epicsSnprintf(pasynUser->errorMessage, pasynUser->errorMessageSize,
                      "%s flag %d: %s", portName, addr, text[r]);
        return asynError;
    }
    setIntegerParam(addr, function, value != 0);
    return asynSuccess;
}

void Vmio12Flags::report(FILE *fp, int details)
{
    fprintf(fp, "%s: VMIO12 at A16 0x%04x, %s, %u errors\n", portName,
            (unsigned)address_, card_.online() ? "online" : "OFFLINE", card_.errors());
    for (unsigned i = 0; i < NFLAGS; i++)
        if (card_.exists(i))
            fprintf(fp, "  flag %u: limit in %d out %d, outputs 0x%02x\n", i,
                    card_.limitIn(i), card_.limitOut(i), card_.outputs(i));
    asynPortDriver::report(fp, details);
}

static const iocshArg a0 = {"port", iocshArgString};
static const iocshArg a1 = {"A16 address", iocshArgInt};
static const iocshArg a2 = {"flag mask (bit n: flag n exists)", iocshArgInt};
static const iocshArg a3 = {"polarity (0xff: inverting)", iocshArgInt};
static const iocshArg a4 = {"writable", iocshArgInt};
static const iocshArg a5 = {"valve pulse [s]", iocshArgDouble};
static const iocshArg a6 = {"move timeout after the pulse [s]", iocshArgDouble};
static const iocshArg *const args[] = {&a0, &a1, &a2, &a3, &a4, &a5, &a6};
static const iocshFuncDef def = {"vmio12FlagsConfigure", 7, args};

static void configure(const iocshArgBuf *a)
{
    if (!a[0].sval || a[1].ival < 0 || a[1].ival > 0xff00 || (a[1].ival & 0xff) ||
        a[2].ival <= 0 || a[2].ival > 077 || a[3].ival < 0 || a[3].ival > 0xff ||
        !(a[5].dval > 0 && a[5].dval <= 2) || !(a[6].dval > 0)) {
        errlogPrintf("vmio12FlagsConfigure: bad arguments\n");
        return;
    }
    new Vmio12Flags(a[0].sval, a[1].ival, a[2].ival, a[3].ival, a[4].ival != 0,
                    a[5].dval, a[6].dval);
}

static void vmio12Register()
{
    iocshRegister(&def, configure);
}
extern "C" {
epicsExportRegistrar(vmio12Register);
}
