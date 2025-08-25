@echo off
REM build.bat - Windows batch script for compiling C++ to WASM
REM New directory structure: src/ contains existing code, src/YASim/ contains YASim files

echo Building YASim WASM module...

REM Check if emcc is already available
where emcc >NUL 2>&1
if %ERRORLEVEL% equ 0 (
    echo Emscripten already active
    goto :compile
)

echo Emscripten not active, setting up environment...

REM Set up Emscripten environment
call D:/flightgear/emscriptem/emsdk activate latest
call D:/flightgear/emscriptem/emsdk_env.bat

REM If emsdk_env didn't work, manually add to PATH
where emcc >NUL 2>&1
if %ERRORLEVEL% neq 0 (
    echo emsdk_env didn't work, trying manual PATH setup...
    set PATH=D:/flightgear/emscriptem/upstream/emscripten;%PATH%
)

REM Final check
where emcc >NUL 2>&1
if %ERRORLEVEL% neq 0 (
    echo Error: emcc still not found
    echo.
    echo Expected location: D:/flightgear/emscriptem/upstream/emscripten/emcc.exe
    echo Please verify this file exists
    dir D:/flightgear/emscriptem/upstream/emscripten/emcc*
    pause
    exit /b 1
)

echo Emscripten activated successfully
emcc --version

:compile
REM Compile C++ to WASM with new directory structure
echo Compiling with new directory structure: src/ and src/YASim/...
emcc src/main.cpp src/ls_matrix.c src/vector_math.c src/tinyxml2.cpp ^
     src/flightgear_state.c src/YASim/wasm_property_system.cpp ^
     src/YASim/yasim-common.cpp src/YASim/Math.cpp src/YASim/Version.cpp src/YASim/FGFDM.cpp ^
     src/YASim/RigidBody.cpp src/YASim/Integrator.cpp src/YASim/FGGround.cpp ^
     src/YASim/Surface.cpp src/YASim/Wing.cpp src/YASim/Ground.cpp src/YASim/Gear.cpp ^
     src/YASim/Propeller.cpp src/YASim/PropEngine.cpp src/YASim/ElectricEngine.cpp src/YASim/YASimAtmosphere.cpp ^
     src/YASim/PistonEngine.cpp src/YASim/TurbineEngine.cpp src/YASim/SimpleJet.cpp ^
     src/YASim/Turbulence.cpp src/YASim/Glue.cpp src/YASim/Hook.cpp src/YASim/Jet.cpp ^
     src/YASim/Launchbar.cpp src/YASim/Rotor.cpp src/YASim/Rotorpart.cpp ^
     src/YASim/ControlMap.cpp src/YASim/Model.cpp src/YASim/Airplane.cpp  ^
     -o yasim.js ^
     -Isrc -Isrc/YASim ^
     -O3 -s WASM=1 ^
     -s EXPORTED_RUNTIME_METHODS=['ccall','cwrap','UTF8ToString','stringToUTF8','lengthBytesUTF8'] ^
     -s EXPORTED_FUNCTIONS=['_malloc','_free'] ^
     -s ALLOW_MEMORY_GROWTH=1 -s MODULARIZE=1 ^
     -s EXPORT_NAME="'YasimModule'" -s ASSERTIONS=1 --bind

if %ERRORLEVEL% neq 0 (
    echo Error: Compilation failed!
    echo.
    echo Make sure you have the following directory structure:
    echo   src/main.cpp
    echo   src/ls_matrix.c
    echo   src/vector_math.c  
    echo   src/flightgear_state.c
    echo   src/YASim/yasim-common.cpp
    echo   src/YASim/Math.cpp
    echo   src/YASim/ (other YASim files)
    echo.
    pause
    exit /b 1
)

echo.
echo Success! Generated files:
if exist yasim.js echo   - yasim.js
if exist yasim.wasm echo   - yasim.wasm
echo.

REM Test if Node.js is available for testing
where node >NUL 2>&1
if %ERRORLEVEL% equ 0 (
    echo Testing WASM module with Node.js...
    node -e "const Module = require('./yasim.js'); Module().then(m => { console.log('Magic number:', m._get_magic_number()); console.log('Add 5+3:', m._add(5, 3)); console.log('YASim WASM test successful!'); }).catch(console.error);"
) else (
    echo Node.js not found - skipping automatic test
    echo You can test by opening index.html in a browser with a local server
)

echo.
echo Build complete! 
echo To test in browser:
echo   1. Start a local server (python -m http.server 8000)
echo   2. Open http://localhost:8000 in your browser
echo   3. Click 'Load WASM Module' to test
echo.
pause