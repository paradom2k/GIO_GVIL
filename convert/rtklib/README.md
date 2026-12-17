# RTKLIB reuse

The GNSS converter is intentionally a thin wrapper around RTKLIB, not a second
RINEX/RTCM/UBX implementation.

Use either:

- `RTKLIB_EX_2.5.1/convbin.exe` for a Windows setup, passed through
  `--convbin`; or
- the RTKLIB 2.5.1 source subset at
  `github_prj/rtklib2.5.1src/RTKLIB-2.5.1/src/` if you want to build a local
  `convbin`/library.

Relevant source modules for later direct integration:

- `rinex.c` — RINEX 2.10–3.04 observation/navigation
- `rtcm.c`, `rtcm2.c`, `rtcm3.c` — RTCM
- `rcvraw.c` and `rcv/` — UBX, NovAtel, Septentrio, Javad, BINEX
- `preceph.c` — SP3/CLK
- `pntpos.c`, `rtkpos.c`, `postpos.c` — SPP/RTK/post-processing

RTKLIB is BSD-2-Clause, Copyright (c) 2007-2020 T. Takasu.  The license text is
in `thirdparty/licenses/RTKLIB-LICENSE.txt`.  Do not copy RTKLIB into the GIO
runtime unless its copyright/license notice is kept.

RINEX 4 and any format not implemented by RTKLIB 2.5.1 are not covered by this
wrapper.
