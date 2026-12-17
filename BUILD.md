# Building GIO_GVIL 1.0 from source

The source tree is self-contained.  Ninja, OpenCV, Eigen, GLFW, Boost-compatible headers, ORB-SLAM3,
DBoW2, g2o and Sophus are bundled under `thirdparty/`; CMake resolves them with paths relative to the
repository root.  Only a compiler and CMake are required, and no `-DGIO_*` dependency paths are needed.

The demo videos are listed in the [README Quick start](README.md#quick-start).

## Check

### Check CMake

```bat
cmake --version
```

Expected: `cmake version 3.31.2`.

### MinGW-w64

Replace `C:\gw64\mingw64\bin` below with your MinGW-w64 `bin` directory:

```bat
set "PATH=C:\gw64\mingw64\bin;%PATH%"
gcc --version
g++ --version
windres --version
```

The GCC line should report:

```text
gcc version 13.2.0 (x86_64-posix-seh-rev1, Built by MinGW-Builds project)
```

### MSVC

Install Build Tools for Visual Studio 2022 with **Desktop development with C++**, including:

- MSVC v143 - VS 2022 C++ x64/x86
- Windows 11 SDK

Open **x64 Native Tools Command Prompt for VS 2022**, or run:

```bat
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
```

Check:

```bat
cl
```

Expected output includes:

```text
Microsoft (R) C/C++ Optimizing Compiler
```

## Build

### MSVC

Replace the `cd` path below with your repository path:

```bat
cd /d C:\Users\gio\Desktop\GIO_GVIL-main\GIO_GVIL-main

set "TMP=%CD%\build_msvc\tmp"
set "TEMP=%TMP%"
if not exist "%TMP%" mkdir "%TMP%"

cmake -S . -B build_msvc -G Ninja -DCMAKE_BUILD_TYPE=Release

cmake --build build_msvc --target gio_run gio_ui -- -j 8
```

Outputs:

```text
build_msvc\gio_run.exe
build_msvc\gio_ui.exe
```

### MinGW-w64

Replace the MinGW path and the `cd` path below with your paths:

```bat
set "PATH=C:\gw64\mingw64\bin;%PATH%"
cd /d C:\dev\GIO_GVIL

set "TMP=%CD%\build_mingw\tmp"
set "TEMP=%TMP%"
if not exist "%TMP%" mkdir "%TMP%"

cmake -S . -B build_mingw -G Ninja -DCMAKE_BUILD_TYPE=Release ^
  -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_RC_COMPILER=windres

cmake --build build_mingw --target gio_run gio_ui -- -j 8
```

Outputs:

```text
build_mingw\gio_run.exe
build_mingw\gio_ui.exe
```

## Runtime DLLs

CMake does not copy runtime DLLs next to the executables.  For MSVC, add `thirdparty\opencv\msvc\bin`
and `bin` (which contains `libomp140.x86_64.dll`) to `PATH`, or copy those DLLs next to the executables.
For MinGW-w64, copy `thirdparty\opencv\mingw\x64\mingw\bin\*.dll` and the MinGW runtime DLLs
(`libgcc_s_seh-1.dll`, `libstdc++-6.dll`, `libgomp-1.dll`, `libwinpthread-1.dll`) next to the
executables, or add both directories to `PATH`.
