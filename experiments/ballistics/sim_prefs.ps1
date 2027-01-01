# Tank Challenge PlayerPrefs: 실험용 값으로 바꾸기 (시뮬레이터를 닫은 상태에서 실행)
#   .\sim_prefs.ps1            -> Simulation 모드, 0.1초 주기, Simple Flat
#   .\sim_prefs.ps1 -Terrain 4 -> Flat And Hills
#   .\sim_prefs.ps1 -Restore   -> 백업해 둔 원래 값으로
param([int]$Terrain = 3, [switch]$Restore)
$key = 'HKCU:\Software\BANGBAEDONG VALLEY Co.,Ltd\tank challenge'
$names = 'Mode_h2088772358', 'RequestInterval_h351497259', 'TerrainIndex_h94292172'
$backup = Join-Path $PSScriptRoot 'sim_prefs_backup.json'
$k = Get-Item $key
if ($Restore) {
    $b = Get-Content $backup | ConvertFrom-Json
    foreach ($n in $names) { Set-ItemProperty -Path $key -Name $n -Value ([long]$b.$n) -Type $(if ($n -like 'Request*') { 'QWord' } else { 'DWord' }) }
} else {
    if (-not (Test-Path $backup)) {
        $o = @{}; foreach ($n in $names) { $o[$n] = $k.GetValue($n) }
        $o | ConvertTo-Json | Set-Content $backup -Encoding utf8
    }
    Set-ItemProperty -Path $key -Name 'Mode_h2088772358' -Value 0 -Type DWord
    Set-ItemProperty -Path $key -Name 'RequestInterval_h351497259' -Value ([BitConverter]::DoubleToInt64Bits(0.1)) -Type QWord
    Set-ItemProperty -Path $key -Name 'TerrainIndex_h94292172' -Value $Terrain -Type DWord
}
$k = Get-Item $key
foreach ($n in $names) { "$n = $($k.GetValue($n))" }
