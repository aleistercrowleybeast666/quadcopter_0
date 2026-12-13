param([ValidateSet('X82','X72','both')][string]$Variant = 'both',[switch]$NoPreview)
$ErrorActionPreference='Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    $binary=(Get-Command FreeCADCmd -ErrorAction Stop).Source
    [void][System.IO.Directory]::CreateDirectory((Join-Path $PWD 'build'))
    $command="exec(compile(open('frame.py',encoding='utf-8-sig').read(),'frame.py','exec'));run('$Variant');quit()"
    $log = Join-Path $PWD "build\$Variant.log"
    $command | & $binary -c -u "$PWD\build\user$Variant.cfg" -s "$PWD\build\system$Variant.cfg" *> $log
    if (($LASTEXITCODE -ne 0) -or !(Select-String -LiteralPath $log -SimpleMatch 'FRAME_VERIFIED' -Quiet)) {
        Get-Content -LiteralPath $log -Tail 10
        throw "FreeCAD failed. See $log"
    }
    Select-String -LiteralPath $log -Pattern 'FRAME_VERIFIED'
    if ((!$NoPreview) -and ($Variant -eq 'both')) {
        python .\preview.py
        if ($LASTEXITCODE -ne 0) {throw 'Rendering failed. Check Python dependencies.'}
    }
} finally {
    Pop-Location
}
