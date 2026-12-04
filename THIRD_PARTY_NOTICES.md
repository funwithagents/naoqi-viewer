# Third-party notices

## NAO URDF (`ros-naoqi/nao_robot`)

`third_party/nao_description/nao.urdf` is vendored unmodified from [ros-naoqi/nao_robot](https://github.com/ros-naoqi/nao_robot) (see `third_party/nao_description/SOURCE`). The NAO model `src/naoqi_viewer/models/nao.xml` is derived from it: kinematics, joint limits, masses and inertias. Both are distributed under the BSD-3-Clause license below.

```
Copyright (c) 2009-2013, A. Hornung, University of Freiburg
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.
    * Neither the name of the University of Freiburg nor the names of its
      contributors may be used to endorse or promote products derived from
      this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.
```

## Pepper URDF (`ros-naoqi/pepper_robot`)

`third_party/pepper_description/pepper.urdf` is vendored unmodified from [ros-naoqi/pepper_robot](https://github.com/ros-naoqi/pepper_robot), with the package's `package.xml` (see `third_party/pepper_description/SOURCE`). The Pepper model `src/naoqi_viewer/models/pepper.xml` is derived from it: kinematics, joint limits, masses and inertias. The package is distributed under the Apache License, Version 2.0, as its `package.xml` states (`<license>Apache 2.0</license>`); the upstream repository carries no separate LICENSE or NOTICE file. The license's text is at https://www.apache.org/licenses/LICENSE-2.0 and in this repository's `LICENSE`.

## Portraits (NASA, public domain)

`src/naoqi_viewer/portraits/*.png` are crops of four NASA photographs on Wikimedia Commons, the faces of the props' pool (specs/props.md). As works of a U.S. federal government agency they are in the public domain; each source and author is listed in `src/naoqi_viewer/portraits/ATTRIBUTION.md`.
