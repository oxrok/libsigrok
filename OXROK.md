# oxrok/libsigrok

This is not a maintained libsigrok. It is the C side of
[oxrok](https://github.com/oxrok/oxrok)'s differential tests: the build
that `tools/diffcli.sh --oracle` runs beside oxrok, so that a ported
driver can be compared with the C driver it was ported from.

## Branches

- `master` is sigrok's `master`, untouched.
- `oxrok` is `master` plus the drivers sigrok never merged, one commit
  series per driver, and the few fixes below. oxrok pins a commit of
  this branch (`docs/DEVICES.md`, "Oracle").

## Rules

1. A driver added here may add to libsigrok's shared code (a config
   key, a new function). It may not change what an existing driver
   does: the goldens recorded for every other driver depend on that.
   Where a vendor's tree changes shared code, the changed copy goes
   into the driver's own directory.
2. No behaviour fixes. A bug in a C driver stays, and oxrok's tests
   record it. The one exception is a fix without which a driver finds
   no device at all, so that nothing of it could be compared; each such
   fix is one commit that says so. A driver that came here from its
   maker may also follow the maker's source to a newer commit, fixes
   included, until oxrok has recorded goldens for it; from then on it
   stays as it is.
3. No vendor firmware, bitstreams or installers, as in oxrok.
4. Each driver's commit names where the code came from and at which
   commit.

## What is on top of sigrok

| What | From | Kind |
|---|---|---|
| `intronix-logicport`, and `usb.c` taking bus number 0 | sigrok pull request 315 | driver |
| `testo`: `sdi->driver` set in scan | oxrok | reachability fix |
| `mastech-ms6514`: scan asks for one frame | oxrok | reachability fix |
| `teleinfo`: scan buffer of two packets | oxrok | reachability fix |
| `wch-ch32h417-libusb` (WeAct Studio Logic Analyzer V2) | WeActStudio.U3LogicAnalyzer | driver |
| `sipeed-slogic-analyzer` (Sipeed SLogic8 U2, SLogic16 U3, SLogic32 U3), and `std_i32_idx()` | sigrok pull request 275 | driver |
| `px-logic` (PX Logic 32, 16 Pro, 16 Plus, 16 Base) | sigrok pull request 284 | driver |
| `logic-boole-16` (Near Field Supply Logic Boole 16) | mgwalkerjr95/libsigrok at `5f521a54`, by the board's maker | driver |
