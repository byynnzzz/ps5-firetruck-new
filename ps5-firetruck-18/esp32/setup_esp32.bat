@echo off
chcp 65001 >nul
setlocal
echo ==============================================
echo   PS5 Fire Truck - ESP32 setup / build / flash
echo ==============================================

rem ---- 1. find ESP-IDF 5.5 ----
set "IDF_TOOLS_PATH=C:\Espressif"
set "IDF="
for /d %%d in ("C:\Espressif\frameworks\esp-idf-v5.5*") do set "IDF=%%d"
if not defined IDF (
  echo [錯誤] 找不到 C:\Espressif\frameworks\esp-idf-v5.5.x ，請先安裝 ESP-IDF 5.5
  pause & exit /b 1
)
echo 使用 ESP-IDF: %IDF%

rem ---- 1b. put the installer's own Python / Git on PATH ----
for /d %%p in ("C:\Espressif\tools\idf-python\*") do set "PYDIR=%%p"
for /d %%g in ("C:\Espressif\tools\idf-git\*") do set "GITDIR=%%g\cmd"
if not defined PYDIR (echo [錯誤] 找不到 C:\Espressif\tools\idf-python & pause & exit /b 1)
if not defined GITDIR (echo [錯誤] 找不到 C:\Espressif\tools\idf-git & pause & exit /b 1)
set "PATH=%PYDIR%;%PYDIR%\Scripts;%GITDIR%;%PATH%"
python --version
git --version

rem ---- 1c. first time: create the Python environment ----
if not exist "C:\Espressif\python_env" (
  echo 第一次執行：建立 Python 環境（需要網路，約 3~5 分鐘）...
  call "%IDF%\install.bat" esp32 || (echo [錯誤] install.bat 失敗 & pause & exit /b 1)
)
call "%IDF%\export.bat" || (echo [錯誤] export.bat 失敗 & pause & exit /b 1)

rem ---- 2. download Bluepad32 (first time only) ----
set "BP=%USERPROFILE%\bluepad32"
if not exist "%BP%\examples\esp32" (
  echo 下載 Bluepad32 ...
  git clone --recursive https://github.com/ricardoquesada/bluepad32.git "%BP%" || (echo [錯誤] git clone 失敗 & pause & exit /b 1)
  pushd "%BP%\external\btstack"
  for %%f in (..\patches\*.patch) do git apply "%%f"
  popd
)

rem ---- 3. put our code in ----
cd /d "%BP%\examples\esp32"
copy /Y "%~dp0my_platform.c" main\my_platform.c >nul
copy /Y "%~dp0main_CMakeLists.txt" main\CMakeLists.txt >nul
findstr /C:"FIRETRUCK_V2" sdkconfig.defaults >nul || type "%~dp0sdkconfig_firetruck.txt" >> sdkconfig.defaults
rem 設定改過的話，刪掉舊的 sdkconfig 讓它重新產生
if exist sdkconfig findstr /C:"CONFIG_FREERTOS_PLACE_FUNCTIONS_INTO_FLASH=y" sdkconfig >nul || del sdkconfig
if not exist sdkconfig idf.py set-target esp32

rem ---- 4. build + flash + monitor ----
echo.
echo Building... (first time 5-10 min)
echo If stuck at Connecting.... hold the BOOT button on the ESP32
echo To leave the monitor press Ctrl and ]
echo.
idf.py build flash monitor
pause
