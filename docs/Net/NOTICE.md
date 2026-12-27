# Third-party notice: the CYW43439 firmware images

The radio driver (`src/kvasir/Net/drivers/Cyw43`) downloads three vendor images into the
CYW43439 at power-up: the WLAN firmware, the CLM (regulatory) blob and the NVRAM (board
tuning). They run on the WLAN chip, not on the microcontroller, and they are **not part of this
repository**. A build that uses the radio calls `kvasir_cyw43_firmware()`
(`cmake/cyw43_firmware.cmake`), which fetches the cyw43-driver
(<https://github.com/georgerobotics/cyw43-driver>) at the tag `KVASIR_CYW43_DRIVER_TAG`
(v1.1.1), and `tools/cyw43_blob_to_header.py` turns its `firmware/w43439A0_7_95_49_00_combined.h`
and `firmware/wifi_nvram_43439.h` into `<kvasir_cyw43_firmware/*.hpp>` in the build tree.

The rest of this repository is MIT licensed (`LICENSE`). The images are not: they come under
the cyw43-driver's own terms, reproduced below as they read in that distribution. In short, as
those texts say:

- under `LICENSE.RP`, use and redistribution only in conjunction with RP2040 or another
  semiconductor device produced by Raspberry Pi Ltd;
- otherwise, under `LICENSE`, for personal and not commercial purposes only;
- either way, a redistribution in binary form - a firmware image that carries the radio's
  images - reproduces the copyright notice, the conditions and the disclaimer in its
  documentation.

The NVRAM header itself carries the line `$ Copyright Broadcom Corporation $`.

This page reports the terms; it is not legal advice. A product that ships the radio's images
reads the cyw43-driver's licence files at the fetched tag itself.

## cyw43-driver `LICENSE.RP`

```
Copyright (C) 2019-2022 George Robotics Pty Ltd

Raspberry Pi Ltd (Licensor) hereby grants to you a non-exclusive license to
use this software solely with the Licensor's microcontroller chip (RP2040) or
any other semiconductor device produced by the Licensor. No other use is
permitted under the terms of this licence.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. The software can only be used and redistributed in conjunction with RP2040
   or any other semiconductor device produced by the Licensor.
2. Redistributions of source code must retain the above copyright notice,
   this list of conditions and the following disclaimer.
3. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE LICENSOR AND COPYRIGHT OWNER "AS IS" AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE LICENSOR OR COPYRIGHT OWNER BE LIABLE FOR
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

This software is also available from the copyright owner under different
terms (see ./LICENSE)
```

## cyw43-driver `LICENSE`

```
Copyright (C) 2019-2022 George Robotics Pty Ltd

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice,
   this list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.
3. Any redistribution, use, or modification in source or binary form is done
   solely for personal benefit and not for any commercial purpose or for
   monetary gain.

THIS SOFTWARE IS PROVIDED BY THE LICENSOR AND COPYRIGHT OWNER "AS IS" AND ANY
EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE LICENSOR OR COPYRIGHT OWNER BE LIABLE FOR
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

This software is also available for use with Raspberry Pi Ltd semiconductor
devices under different terms (see ./LICENSE.RP).

For commercial licensing options please email contact@georgerobotics.com.au
```
