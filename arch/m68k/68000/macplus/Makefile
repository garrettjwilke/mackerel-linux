obj-y += config.o ints.o early.o fault.o
obj-$(CONFIG_MACPLUS_RADIUS16) += radius.o
# (sound: the networking kernels; the single disk has no room)
obj-$(CONFIG_NET) += sound.o sndfill.o
obj-$(CONFIG_INPUT) += keyboard.o
obj-$(CONFIG_MACPLUS_FLOPPY) += floppy.o iwm.o
ifeq ($(CONFIG_MACPLUS_FLOPPY),)
obj-$(CONFIG_MACPLUS_HDROOT) += hdroot.o
endif
obj-$(CONFIG_MACPLUS_MOUSE) += mouse.o
obj-$(CONFIG_MACPLUS_PROF) += prof.o
obj-$(CONFIG_MACPLUS_SCSI) += scsi.o
obj-$(CONFIG_MACPLUS_ENSC) += ensc.o
# (the EN/SC probes first: the DaynaPORT probe skips the IDs it found empty)
obj-$(CONFIG_MACPLUS_DAYNA) += dayna.o
