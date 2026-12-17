# FreeBSD SocketCAN (PF_CAN)

A Linux-API-compatible CAN_RAW socket stack for FreeBSD, ported from NetBSD's
`sys/netcan` and re-aligned to the Linux SocketCAN UAPI, plus drivers for
SPI-attached CAN controllers and a serial-line (slcan) bridge.

## Status
- `PF_CAN`/`AF_CAN` (48) domain, `CAN_RAW` `SOCK_RAW` protocol.
- Classic CAN (`CAN_MTU` = 16) **and CAN FD** (`CANFD_MTU` = 72). CAN XL deferred.
- Linux option level/numbers: `SOL_CAN_RAW` = 101, `CAN_RAW_FILTER`,
  `CAN_RAW_ERR_FILTER`, `CAN_RAW_LOOPBACK`, `CAN_RAW_RECV_OWN_MSGS`,
  `CAN_RAW_JOIN_FILTERS`, `CAN_RAW_FD_FRAMES` implemented.
- CAN FD: frame type detected by length; `CAN_RAW_FD_FRAMES` gates FD tx (EINVAL
  otherwise) and rx (FD frames withheld from classic-only sockets); kernel marks
  rx FD frames with `CANFD_FDF`.
- Error message frames (`CAN_ERR_FLAG`, `can/error.h`), delivered to sockets
  that enable them with `CAN_RAW_ERR_FILTER`.
- `vcan` virtual interface (software loopback), created with
  `ifconfig vcan0 create`; FD-capable (default MTU 72, `SIOCSIFMTU` 16 or 72).
- Netlink: `vcan` is manageable over `NETLINK_ROUTE`
  (`RTM_NEWLINK`/`GETLINK`/`DELLINK`, link kind "vcan") via the generic
  `if_clone` netlink path, so Linux `ip link add vcanN type vcan` works (the
  requested name must match the `vcan`+unit pattern). `can/netlink.h` provides
  the Linux `IFLA_CAN_*` UAPI definitions; no driver implements them yet.
- Loadable module (`can.ko`); also wired for static `options CAN`.

## Hardware drivers

Both attach as spibus children from the device tree and present a `canN`
interface. SPI transfers sleep, so interrupt and transmit work runs on a
taskqueue, and the first chip access is deferred to a config_intrhook.

| Driver | Chip | Compatible | Sysctls (`dev.<driver>.N.`) |
|--------|------|------------|-----------------------------|
| `mcp2515` (`sys/dev/mcp2515`) | MCP2515, classic CAN 2.0B | `microchip,mcp2515` | `bitrate` |
| `mcp251xfd` (`sys/dev/mcp251xfd`) | MCP2517FD/MCP2518FD/MCP251863, CAN FD | `microchip,mcp2517fd`, `microchip,mcp2518fd`, `microchip,mcp251863` | `bitrate`, `dbitrate`, `txattempts`, `berr_reporting` |

- `mcp2515`: edge-triggered INT. No error frames.
- `mcp251xfd`: MTU 16 runs the chip in CAN 2.0 mode, MTU 72 in CAN FD mode
  with bit rate switching. INT is level-triggered (`IRQ_TYPE_LEVEL_LOW`): the
  filter masks the line and the task unmasks it once the interrupt flags
  are drained. Reports error-state changes, RX overflow, TX abort and
  (optionally) bus errors as error frames.
- The SPI controller must pass bus resources and interrupts on to its
  children; `rk_spi` and `aw_spi` do. The GPIO controller wired to INT
  must map FDT interrupt specifiers, as `rk_gpio` does.

## Files
| File | Role |
|------|------|
| `can.h`, `can/raw.h`, `can/error.h`, `can/netlink.h` | UAPI (Linux-compatible, +BSD `sa_len`) |
| `can_var.h` | kernel-internal prototypes |
| `can_pcb.[ch]` | per-socket control block, filter store/match |
| `can.c` | protosw methods, send path, ctloutput |
| `can_domain.c` | domain registration + module glue |
| `if_can.c` | receive-side fan-out (`can_input()`), BPF tap |
| `if_vcan.c` | `vcan` cloned pseudo-interface |
| `if_cantap.c` | `slcanN` interface backed by `/dev/slcanN` (CAN tun/tap) for userspace drivers |

Elsewhere in the tree:

| Path | Role |
|------|------|
| `sys/dev/mcp2515`, `sys/dev/mcp251xfd` | SPI CAN controller drivers |
| `usr.sbin/slcand`, `libexec/rc/rc.d/slcand` | serial-line (slcan) adapter daemon on top of `slcanN` |
| `share/man/man4/{can,vcan,slcan}.4` | manual pages |
| `tests/sys/netcan` | ATF tests |

## Build & load

The base edits to `sys/sys/socket.h` (AF_CAN/PF_CAN/AF_MAX) require the kernel
headers to match.  Two paths:

1. Full build (recommended once):
   ```
   cd /usr/src
   make -j$(sysctl -n hw.ncpu) buildworld buildkernel KERNCONF=GENERIC
   make installkernel installworld && reboot
   ```
   Then build the modules:
   ```
   cd /usr/src/sys/modules/can && make && make load
   cd /usr/src/sys/modules/mcp251xfd && make && make load   # or mcp2515
   ```

2. Static kernel: add `options CAN` to your kernel config, `make buildkernel`.

## Smoke test
```
ifconfig vcan0 create
ifconfig vcan0 up
candump vcan0 &
cansend vcan0 123#deadbeef
```
`tcpdump -i vcan0` decodes frames (DLT_CAN_SOCKETCAN).  `can-utils`
(`candump`, `cansend`, `cangen`) build from ports/source.

## ATF tests
`tests/sys/netcan/can_raw_test.c` (11 cases: loopback, recv-own, loopback-off,
filters incl. inverted, FD tx/rx + gating, sockopt round-trip, bad-ifindex bind,
ENETDOWN).  Built and run via the normal test path in a full world:
```
cd /usr/src && make buildworld && make installworld    # installs /usr/tests
kyua test -k /usr/tests/Kyuafile sys/netcan            # vnet-jail isolated
```
Each case runs in its own vnet jail (`required_kmods="can"`).  For a quick
dev-loop check without buildworld, compile directly against the private atf lib
and run each case as root:
```
cc -o can_raw_test tests/sys/netcan/can_raw_test.c /usr/lib/libprivateatf-c.so.1
for t in $(./can_raw_test -l | sed -n 's/^ident: //p'); do sudo ./can_raw_test $t; done
```

## Not yet implemented
CAN XL, netlink link configuration of hardware interfaces
(`ip link set canN type can bitrate ...`; bit rates are set via sysctl), BCM/
ISOTP/J1939, manual pages for the hardware drivers.  The receive fan-out is a
direct call from the driver (`can_input()`), with no `NETISR_CAN`.
