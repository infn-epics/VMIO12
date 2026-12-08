TOP = .
include $(TOP)/configure/CONFIG
DIRS += configure vmio12Sup
vmio12Sup_DEPEND_DIRS = configure
include $(TOP)/configure/RULES_TOP
