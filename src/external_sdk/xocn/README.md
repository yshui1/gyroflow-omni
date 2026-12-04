# Sony X-OCN desktop preview

The optional MDK reader, for Windows x64 and macOS (Apple silicon and Intel), opens Sony FX5 X-OCN family H MXF files in place. The player displays an SDR preview at half the active raster width and height and presents the first two PCM audio channels as stereo. Lens calibration uses the same half-resolution decode and fits the profile at the original raster size. Gyroflow uses the original MXF for motion data, timing, and source dimensions. Desktop rendering and optical synchronization require transcoded footage.

## Build and run on Windows

Use an x64 Visual Studio developer shell with CMake, NMake and clang-cl on PATH. Use the [MDK SDK](https://github.com/wang-bin/mdk-sdk) and ABI headers from the same build. Extract the ABI package into the SDK so `include/abi/mdk/FrameReader.h` is present. The local build was tested with MDK 0.40.1 and ABI 20261112.

```powershell
cmake -S src/external_sdk/xocn -B target/mdk-xocn -G "NMake Makefiles" -DCMAKE_CXX_COMPILER=clang-cl -DCMAKE_BUILD_TYPE=Release "-DMDK_SDK=C:/path/to/mdk-sdk"
cmake --build target/mdk-xocn
```

`just mdk` builds this reader into the MDK SDK beside `mdk-crm`, and `just deploy` ships it with the matching `mdk.dll`. For a release, build against the SDK the reader was tested with: `just mdk --sdk-from <that SDK>`.

Place `mdk-xocn.dll` beside the Gyroflow executable and matching MDK runtime. The reader looks for the Sony RAW Development SDK 6.0 DLL in this order: the path in `GYROFLOW_SONY_RAW_DLL`; the absolute path written as one line of UTF-8 text to `SonyRawDev.path` in the executable's folder; the copy DaVinci Resolve installs (`%ProgramFiles%\Blackmagic Design\DaVinci Resolve\SonyRawDev.dll`), if its file version is 6. The test used Sony RAW Development SDK 6.0.0.06160_7101. The Sony library is loaded at runtime and is outside this build. [Sony RAW SDK program](https://pro.sony/s3/2026/10/28072308/Sony_X-OCN_WhitePaper_v3.1.pdf#page=21)

## Build and run on macOS

`just mdk` builds `libmdk-xocn.dylib` (universal) into the SDK's `mdk.framework` beside `libmdk-crm.dylib`; the framework ships in `Contents/Frameworks`, and `just deploy` copies the reader from the SDK. To build it alone, with CMake and Xcode's clang:

```bash
cmake -S src/external_sdk/xocn -B ext/mdk-xocn-build -DCMAKE_BUILD_TYPE=RelWithDebInfo "-DCMAKE_OSX_ARCHITECTURES=arm64;x86_64" -DMDK_SDK=$PWD/ext/mdk-sdk
cmake --build ext/mdk-xocn-build
```

The reader looks for the Sony RAW Development SDK 6.0 library (`libSonyRawDev.dylib`) in this order: the path in `GYROFLOW_SONY_RAW_DLL`; the absolute path written as one line of UTF-8 text to `SonyRawDev.path` in `~/Library/Application Support/Gyroflow/` or beside the executable; the copy DaVinci Resolve installs (`/Applications/DaVinci Resolve/DaVinci Resolve.app/Contents/Libraries/libSonyRawDev.dylib`). Its `getVersion` must report 6.0. Resolve 21.0.4 ships SDK 6.0.0.06160_7101 for arm64 and x86_64, the build tested on Windows. The library is signed by another developer, so a hardened-runtime build needs the `com.apple.security.cs.disable-library-validation` entitlement, which `just deploy` gives the Developer ID build.

Both adapters use the RAW control and buffer layout documented by [Dec18studios/fx5-xocn-tools](https://github.com/Dec18studios/fx5-xocn-tools).
