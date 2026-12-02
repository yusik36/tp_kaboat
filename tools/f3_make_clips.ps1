# 가산 F3 시험 세트: Windows 한국어 TTS(Microsoft Heami)로 tools/f3_voice_set.csv 문장을 16 kHz 모노 wav 로 만듦
#   Windows PowerShell 에서:  powershell -ExecutionPolicy Bypass -File tools\f3_make_clips.ps1 [-Set B]
#   -Set B 면 검증 세트 tools/f3_voice_set_B.csv (A 로 기준을 정한 뒤 한 번만 돌림)
#   말 빠르기 두 가지(Rate 0, +3) -> tools/f3_clips/<id>_r0.wav, <id>_r3.wav
#   잡음 섞기는 tools/f3_voice_eval.py 가 함 (조건별로)
param([string]$Set = 'A')
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$out = Join-Path $here 'f3_clips'
New-Item -ItemType Directory -Force $out | Out-Null
Add-Type -AssemblyName System.Speech
$s = New-Object System.Speech.Synthesis.SpeechSynthesizer
$s.SelectVoice('Microsoft Heami Desktop')
$fmt = New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(16000, [System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen, [System.Speech.AudioFormat.AudioChannel]::Mono)
$csv = 'f3_voice_set.csv';  if ($Set -eq 'B') { $csv = 'f3_voice_set_B.csv' }
$rows = Get-Content (Join-Path $here $csv) -Encoding UTF8 | ConvertFrom-Csv
foreach ($r in $rows) {
    foreach ($rate in 0, 3) {
        $f = Join-Path $out ("{0}_r{1}.wav" -f $r.id, $rate)
        $s.Rate = $rate
        $s.SetOutputToWaveFile($f, $fmt)
        $s.Speak($r.text)
        $s.SetOutputToNull()
    }
}
$s.Dispose()
"{0} 문장 x 2 빠르기 -> {1}" -f $rows.Count, $out
