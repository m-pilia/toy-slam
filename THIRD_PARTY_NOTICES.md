# Licences and third-party notices

## This repository

| Files | Licence |
|-------|---------|
| Original code and documentation (everything not listed below) | MIT, [LICENSE](LICENSE) |
| `native/vins/upstream/` | Vendored VINS-Mono, GPL-3.0-only ([`LICENCE`](native/vins/upstream/LICENCE)); parts of it carry other notices, see below |
| `native/vins/src/{tracker,estimator,pose_graph}_runner.cpp` | GPL-3.0-only: adapted from the VINS-Mono ROS nodes |
| `gradlew`, `gradlew.bat`, `gradle/wrapper/gradle-wrapper.jar` | Gradle wrapper, Apache-2.0 (header and `META-INF/LICENSE` in the jar) |

`libvins_core.so`, the crates that build or link it (`vins_sys`,
`slam_core`, `toy_slam_native`, `toy_slam_cli`; their manifests declare
`GPL-3.0-or-later`), the APK and the CLI are combined works with VINS-Mono
and can only be distributed under GPLv3.

## Vendored code in `native/vins/upstream/`

VINS-Mono by the HKUST Aerial Robotics Group
([HKUST-Aerial-Robotics/VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono),
commit `90dabb5`), released under GPLv3; changes are listed in
[`native/vins/UPSTREAM.md`](native/vins/UPSTREAM.md). It includes code from
other projects:

| Path | Origin | Licence as stated |
|------|--------|-------------------|
| `camera_model/` | [CamOdoCal](https://github.com/hengli/camodocal), © 2013 Lionel Heng | CamOdoCal's `LICENSE.txt`: CC-BY-SA (links version 2.0); the vendored files carry no notice |
| `pose_graph/src/ThirdParty/DBoW/` | [DBoW2](https://github.com/dorian3d/DBoW2), Dorian Gálvez-López | `DBoW2.h`: CC BY-NC-SA 3.0; the other files point to a `LICENSE.txt` that VINS-Mono does not ship. Current DBoW2: BSD-style, text below |
| `pose_graph/src/ThirdParty/DUtils/`, `DVision/` | [DLib](https://github.com/dorian3d/DLib), Dorian Gálvez-López | Headers: LGPL-3.0-or-later. Current DLib: BSD-style, same text as DBoW2 below |
| `support_files/brief_k10L6.bin`, `brief_pattern.yml` | BRIEF vocabulary and pattern from [DLoopDetector](https://github.com/dorian3d/DLoopDetector), Dorian Gálvez-López (vocabulary converted to binary by VINS-Mono) | DLoopDetector: BSD-style, same text as DBoW2 below |
| `vins_estimator/src/initial/solve_5pts.cpp` (`vins_cv`) | OpenCV 3 `calib3d/src/five-point.cpp`, © 2013 Bo Li, ETH Zurich | BSD-3-Clause, notice in the file |

### Open licence questions

These come with upstream VINS-Mono and are not resolved by this repository:

- CamOdoCal's CC-BY-SA (version 2.0 as linked) is not compatible with the
  GPL; only CC BY-SA 4.0 is one-way compatible with GPLv3.
- The vendored `DBoW2.h` states CC BY-NC-SA 3.0, which forbids commercial
  use and is not GPL-compatible. The author later released DBoW2, DLib and
  DLoopDetector under the BSD-style licence below, whose condition 3
  requires notifying the author of any redistribution, source or binary.

Do not use or redistribute the APK, the CLI or `native/vins/` commercially
without resolving these. When redistributing, notify the DBoW2 author as
the BSD-style licence requires.

### DBoW2 licence

DLib and DLoopDetector use the same text, with their own name in the first
line.

```
DBoW2: bag-of-words library for C++ with generic descriptors

Copyright (c) 2015 Dorian Galvez-Lopez. http://doriangalvez.com
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions
are met:
1. Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright
   notice, this list of conditions and the following disclaimer in the
   documentation and/or other materials provided with the distribution.
3. The original author of the work must be notified of any 
   redistribution of source code or in binary form.
4. Neither the name of copyright holders nor the names of its
   contributors may be used to endorse or promote products derived
   from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
''AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL COPYRIGHT HOLDERS OR CONTRIBUTORS
BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.

If you use it in an academic work, please cite:

  @ARTICLE{GalvezTRO12,
    author={G\'alvez-L\'opez, Dorian and Tard\'os, J. D.}, 
    journal={IEEE Transactions on Robotics},
    title={Bags of Binary Words for Fast Place Recognition in Image Sequences},
    year={2012},
    month={October},
    volume={28},
    number={5},
    pages={1188--1197},
    doi={10.1109/TRO.2012.2197158},
    ISSN={1552-3098}
  }
```

VINS-Mono and CamOdoCal also ask to be cited in academic works; see their
READMEs.

## Libraries in the built binaries

Fetched at build time (`container/build_deps.sh`, `native/Cargo.lock`,
`gradle/libs.versions.toml`), not stored in this repository. All are
compatible with GPLv3.

| Library | Licence | Where |
|---------|---------|-------|
| Ceres Solver 2.1.0 (with miniglog) | BSD-3-Clause | static in `libvins_core.so` |
| OpenCV 4.14.0 | Apache-2.0 | static in `libvins_core.so`; the host build also bundles zlib (Zlib), libpng (libpng-2.0) and libjpeg-turbo (IJG, BSD-3-Clause, Zlib), the Android SDK its own `3rdparty` libraries |
| Eigen 3.4.0 | MPL-2.0 | headers |
| Boost 1.93.0 | BSL-1.0 | headers |
| LLVM libc++ (`libc++_shared.so`, NDK r30) | Apache-2.0 WITH LLVM-exception | APK |
| Rust crates (Rerun SDK and its dependencies, `jni`, `glam`, …; about 380) | Mostly MIT and/or Apache-2.0; also Unicode-3.0, Zlib, ISC, BSD-2-Clause, BSD-3-Clause, BSL-1.0, MPL-2.0, CC0-1.0, CDLA-Permissive-2.0, IJG | `libtoy_slam_native.so`, `toy_slam_cli` |
| AndroidX, Jetpack Compose, Kotlin standard library | Apache-2.0 | APK |

Per-crate licences: `cargo metadata --manifest-path native/Cargo.toml
--format-version 1` (field `license`).

## Distributing binaries

The APK and the CLI do not embed any licence texts. Anyone handing out a
build must include:

- the GPLv3 text and the complete corresponding source: this repository at
  the commit built, including `container/`, which fetches and builds the
  dependencies;
- this file and the licence texts and copyright notices of the libraries
  above (the BSD, MIT, ISC, Zlib and similar licences require them in
  binary distributions; Apache-2.0 also requires the libraries' `NOTICE`
  files).
