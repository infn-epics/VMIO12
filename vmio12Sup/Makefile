TOP=..
include $(TOP)/configure/CONFIG

# VME targets only (devLib VME support)
LIBRARY_IOC_RTEMS += vmio12
LIBRARY_IOC_vxWorks += vmio12

vmio12_SRCS += vmio12Core.cpp
vmio12_SRCS += drvVmio12Flags.cpp
vmio12_LIBS += asyn
vmio12_LIBS += $(EPICS_BASE_IOC_LIBS)

DBD += vmio12.dbd
DB += vmio12Card.template
DB += vmio12Flag.template

include $(TOP)/configure/RULES
