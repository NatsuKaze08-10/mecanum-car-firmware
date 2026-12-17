@echo off
chcp 65001 >nul
setlocal
set "CLI=D:\Arduino\resources\app\lib\backend\resources\arduino-cli.exe"
set "BUILD=C:\mecanum_ao_build"
set "PORT=%~1"
if "%PORT%"=="" set "PORT=COM5"
set "FQBN=esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=opi,CDCOnBoot=cdc,UploadSpeed=921600"

if not exist "%CLI%" (
  echo Arduino CLI not found: %CLI%
  pause
  exit /b 1
)

echo Compiling...
"%CLI%" compile --fqbn "%FQBN%" --build-path "%BUILD%" "%~dp0."
if errorlevel 1 (
  echo Compile failed.
  pause
  exit /b 1
)

echo Uploading to %PORT%...
"%CLI%" upload -p "%PORT%" --fqbn "%FQBN%" --input-dir "%BUILD%"
if errorlevel 1 (
  echo Upload failed. Check COM port and BOOT/RESET.
  pause
  exit /b 1
)

echo Done.
pause
