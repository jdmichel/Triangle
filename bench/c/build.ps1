# Builds bench.exe against the reference's Release static library, with the
# same compiler settings as the library (/O2 /fp:strict /MT).
# Build the reference first: msbuild reference\triangle.slnx -p:Configuration=Release -p:Platform=x64
$ErrorActionPreference = 'Stop'
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
$vsdir = & $vswhere -latest -products * -property installationPath
$vcvars = Join-Path $vsdir 'VC\Auxiliary\Build\vcvars64.bat'
$ref = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\reference')
Push-Location $PSScriptRoot
try {
    cmd /c "`"$vcvars`" >nul && cl /nologo /O2 /fp:strict /MT /DNDEBUG /I`"$ref`" bench.c `"$ref\build\Release\triangle-static.lib`" /Fe:bench.exe"
    if ($LASTEXITCODE -ne 0) { throw "cl failed with exit code $LASTEXITCODE" }
    Remove-Item -ErrorAction SilentlyContinue bench.obj
}
finally {
    Pop-Location
}
