@echo off
REM build.bat - Windows batch script for compiling C++ to WASM
REM Requires Emscripten SDK to be installed and activated

echo Building YASim WASM module...

REM Check if emcc is available (fixed to prevent nul file creation)
where emcc >NUL 2>&1
if %ERRORLEVEL% neq 0 (
    echo Error: emcc not found. Please install and activate Emscripten SDK.
    echo.
    echo Installation steps:
    echo 1. git clone https://github.com/emscripten-core/emsdk.git
    echo 2. cd emsdk
    echo 3. emsdk install latest
    echo 4. emsdk activate latest
    echo 5. emsdk_env.bat
    echo.
    pause
    exit /b 1
)

REM Compile C++ to WASM
echo Compiling main.cpp, ls_matrix.c, vector_math.c, and flightgear_state.c to yasim.js...
emcc main.cpp ls_matrix.c vector_math.c flightgear_state.c -o yasim.js ^
    -O3 ^
    -s WASM=1 ^
    -s EXPORTED_RUNTIME_METHODS=['ccall','cwrap'] ^
    -s ALLOW_MEMORY_GROWTH=1 ^
    -s MODULARIZE=1 ^
    -s EXPORT_NAME="'YasimModule'" ^
    -s ASSERTIONS=1 ^
    --bind

if %ERRORLEVEL% neq 0 (
    echo Error: Compilation failed!
    pause
    exit /b 1
)

echo.
echo Success! Generated files:
if exist yasim.js echo   - yasim.js
if exist yasim.wasm echo   - yasim.wasm
echo.

REM Test if Node.js is available for testing (fixed redirection)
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