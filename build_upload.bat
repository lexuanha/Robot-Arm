@echo off
setlocal

set "UPLOAD_PORT=%~1"
if "%UPLOAD_PORT%"=="" set "UPLOAD_PORT=COM13"

set "PLATFORMIO=%USERPROFILE%\.platformio\penv\Scripts\platformio.exe"
if not exist "%PLATFORMIO%" (
    echo ERROR: PlatformIO was not found at "%PLATFORMIO%".
    exit /b 1
)

pushd "%~dp0"
"%PLATFORMIO%" run
if errorlevel 1 goto failed

"%PLATFORMIO%" run --target upload --upload-port "%UPLOAD_PORT%"
if errorlevel 1 goto failed

echo Build and upload completed successfully on %UPLOAD_PORT%.
popd
exit /b 0

:failed
set "RESULT=%ERRORLEVEL%"
popd
exit /b %RESULT%
