# Builds triangle_prof.dll (same flags as the reference library) with a linker
# map, so the C# sampling profiler can attribute samples to C functions.
$ErrorActionPreference = 'Stop'
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
$vsdir = & $vswhere -latest -products * -property installationPath
$vcvars = Join-Path $vsdir 'VC\Auxiliary\Build\vcvars64.bat'
$ref = Resolve-Path (Join-Path $PSScriptRoot '..\..\..\reference')
$out = Join-Path $PSScriptRoot 'prof'
New-Item -ItemType Directory -Force $out | Out-Null
Push-Location $out
try {
    cmd /c "`"$vcvars`" >nul && cl /nologo /O2 /fp:strict /MT /DNDEBUG /DNO_TIMER /D_CRT_SECURE_NO_WARNINGS /LD /FAsc /Fatriangle_prof.asm `"$ref\triangle.c`" /link /DEF:`"$ref\triangle.def`" /MAP:triangle_prof.map /OUT:triangle_prof.dll"
    if ($LASTEXITCODE -ne 0) { throw "cl failed with exit code $LASTEXITCODE" }
}
finally {
    Pop-Location
}
