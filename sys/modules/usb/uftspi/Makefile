S=	${SRCTOP}/sys

.PATH: $S/dev/usb/misc

KMOD=	uftspi
SRCS=	uftspi.c
SRCS+=	opt_bus.h opt_usb.h opt_platform.h \
	device_if.h bus_if.h usb_if.h usbdevs.h spibus_if.h

.include <bsd.kmod.mk>
