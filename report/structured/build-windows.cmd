@echo off
setlocal
pushd "%~dp0"
set "PATH=D:\workspace\texlive\bin\windows;%PATH%"
set "LC_ALL=C"
latexmk.exe -xelatex -interaction=nonstopmode -file-line-error -halt-on-error -outdir=build main.tex
if errorlevel 1 (
  pause
  exit /b 1
)
copy /Y "build\main.pdf" "..\..\docs\RDW-structured.pdf"
popd
