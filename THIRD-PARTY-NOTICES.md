# Third-party notices

The [MIT license](LICENSE) covers the code written for this repository. These files come from others:

## Gradle wrapper

- Files: `gradlew`, `gradlew.bat`, `gradle/wrapper/gradle-wrapper.jar`, unmodified
- Origin: [Gradle](https://github.com/gradle/gradle) 9.4.1, copyright the original authors
- License: [Apache License 2.0](https://www.apache.org/licenses/LICENSE-2.0); its text is also inside the
  jar as `META-INF/LICENSE`

## Phoenix 6 vendordep

- Files: `vendordeps/Phoenix6-27.0.0-beta-1.json` and its copy in `example/vendordeps/`, unmodified
- Origin: Cross The Road Electronics, from
  [Phoenix6-Examples](https://github.com/CrossTheRoadElec/Phoenix6-Examples/tree/2027_beta1)
- Terms: the file only tells Gradle where to download Phoenix 6. Phoenix 6 itself is not in this
  repository. It is proprietary software under the CTRE end user license agreement
  (`CTRE_LICENSE.txt` in the Phoenix 6 downloads).

## WPILib project template

- Files: `example/settings.gradle`, unmodified; `example/build.gradle` and
  `example/src/main/java/first/Main.java`, shortened and changed
- Origin: [WPILib](https://github.com/wpilibsuite/allwpilib) 2027.1-1.0-beta
- License:

```
Copyright (c) 2009-2026 FIRST and other WPILib contributors
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
   * Redistributions of source code must retain the above copyright
     notice, this list of conditions and the following disclaimer.
   * Redistributions in binary form must reproduce the above copyright
     notice, this list of conditions and the following disclaimer in the
     documentation and/or other materials provided with the distribution.
   * Neither the name of FIRST, WPILib, nor the names of other WPILib
     contributors may be used to endorse or promote products derived from
     this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY FIRST AND OTHER WPILIB CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY NONINFRINGEMENT AND FITNESS FOR A PARTICULAR
PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL FIRST OR CONTRIBUTORS BE LIABLE FOR
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
```
