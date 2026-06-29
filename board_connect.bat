@echo off
chcp 65001 >nul
echo ========================================
echo   RK3588 Board Internet Connector
echo ========================================
echo.

:: Check adb connection
echo [1/4] Checking ADB connection...
adb devices 2>&1 | findstr "device" >nul
if %errorlevel% neq 0 (
    echo [FAIL] No ADB device found. Please connect the board via USB.
    pause
    exit /b 1
)
echo [OK] ADB device connected

:: Start proxy server if not running
echo [2/4] Starting HTTP proxy server...
curl -x http://127.0.0.1:18888 -s -o nul http://httpbin.org/ip 2>&1
if %errorlevel% neq 0 (
    echo Starting proxy server...
    start /B pythonw "D:\3588调\proxy_server.py" >nul 2>&1
    timeout /t 2 /nobreak >nul
    curl -x http://127.0.0.1:18888 -s -o nul http://httpbin.org/ip 2>&1
    if %errorlevel% neq 0 (
        echo [FAIL] Proxy server failed to start.
        pause
        exit /b 1
    )
)
echo [OK] Proxy server running

:: Set up ADB forward
echo [3/4] Setting up ADB port forward...
adb forward tcp:12222 tcp:22 >nul 2>&1
echo [OK] Port forward 12222 -> board:22

:: Establish SSH reverse tunnel
echo [4/4] Establishing SSH reverse tunnel...
ssh -i "D:\3588调\ssh_key" -o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL -R 18888:127.0.0.1:18888 root@localhost -p 12222 -N -f 2>&1
if %errorlevel% neq 0 (
    echo [FAIL] SSH tunnel failed.
    pause
    exit /b 1
)
echo [OK] SSH tunnel established

:: Test connectivity
echo.
echo Testing board internet connectivity...
adb shell "curl -x http://localhost:18888 -s -o /dev/null -w 'HTTP: %%{http_code}\n' http://httpbin.org/ip"
echo.
echo ========================================
echo   Board is now online!
echo   Proxy: localhost:18888
echo ========================================
pause
