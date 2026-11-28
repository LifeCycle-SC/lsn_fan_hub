@echo off
rem 编译 PIOC 汇编并生成 C 数组 ..\src\argb_in_inc.h
cd /d "%~dp0"
set TOOL=..\..\..\..\..\..\CH32X035EVT\EVT\EXAM\PIOC\Tool_Manual\Tool
"%TOOL%\WASM53B.EXE" ARGB_IN
if errorlevel 1 goto end
"%TOOL%\BIN_HEX.EXE" ARGB_IN.BIN ..\src\argb_in_inc.h /C
:end
