# Building the Pico Firmware

These commands build `pico/build/p01_motion.uf2` from a clean checkout on the
Windows development machine. They are the commands used for this project.

## SDK and toolchain

The build uses:

- Pico SDK `2.3.1` at
  `C:\Users\HP\.pico-sdk\sdk\2.3.1`
- Arm GNU Toolchain `16.2.Rel1` at
  `C:\Users\HP\.pico-sdk\toolchain\16.2.Rel1\PFiles64\Arm\GNU Toolchain mingw-w64-x86_64-arm-none-eabi\16.2 rel1`
- CMake `4.4.4` at
  `C:\Users\HP\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin\cmake.exe`
- Ninja `1.13.2` at
  `C:\Users\HP\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin\ninja.exe`
- Python 3 (`3.12.4` was found by CMake)

The plain `cmake` command resolves to a different version (`4.3.1`) from
Python's Scripts directory in this environment, so the commands below invoke
the explicit CMake path. The matching `mingw64\bin` directory is on `PATH` so
CMake uses the Ninja listed above.

`pico/CMakeLists.txt` includes
`${PICO_SDK_PATH}/external/pico_sdk_import.cmake`. If `PICO_SDK_PATH` is not
set as a CMake variable, the file reads the `PICO_SDK_PATH` environment
variable. The SDK's toolchain configuration finds
`arm-none-eabi-gcc` from `PICO_TOOLCHAIN_PATH` and `PATH`. CMake reports
`The C compiler identification is GNU 16.2.1`.

## Clean build from PowerShell

Run these commands from `D:\Projects\monolith\p01-motion`:

```powershell
Remove-Item -Recurse -Force pico\build -ErrorAction SilentlyContinue

$env:PICO_SDK_PATH = 'C:\Users\HP\.pico-sdk\sdk\2.3.1'
$env:PICO_TOOLCHAIN_PATH = 'C:\Users\HP\.pico-sdk\toolchain\16.2.Rel1\PFiles64\Arm\GNU Toolchain mingw-w64-x86_64-arm-none-eabi\16.2 rel1'
$mingw = 'C:\Users\HP\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin'
$cmake = "$mingw\cmake.exe"
$env:PATH = "$mingw;$env:PICO_TOOLCHAIN_PATH\bin;$env:PATH"

& $cmake -S pico -B pico/build -G Ninja -DCMAKE_BUILD_TYPE=Release
& $cmake --build pico/build
```

On a clean build directory where Picotool 2.3.0 is not already installed,
CMake downloads and builds Picotool under `pico/build/_deps`, which requires
network access. In this environment that build used host MinGW GCC 16.2.0.
The resulting firmware image is:

```text
pico\build\p01_motion.uf2
```

The Pico build directory is ignored by the repository via
`p01-motion/.gitignore`.
