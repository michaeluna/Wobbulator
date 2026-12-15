param(
  [Parameter(Mandatory)] [string] $ArduinoCli,
  [Parameter(Mandatory)] [string] $MozziPath,
  [Parameter(Mandatory)] [string] $OutputDirectory
)

$ErrorActionPreference = 'Stop'
$temp = Join-Path ([IO.Path]::GetTempPath()) ('wobbulator-mozzi-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $temp | Out-Null
try {
  $library = Join-Path $temp 'Mozzi'
  Copy-Item -LiteralPath $MozziPath -Destination $library -Recurse
  $header = Join-Path $library 'internal/MozziGuts.hpp'
  $source = [IO.File]::ReadAllText($header)
  $original = '  audioOutput(output_buffer.read());'
  if ($source.IndexOf($original) -lt 0 -or $source.IndexOf($original) -ne $source.LastIndexOf($original)) {
    throw 'Expected exactly one Mozzi buffered output callback'
  }
  $replacement = @"
  // Diagnostic only: latch the Nano D13 LED at the actual sample deadline.
  if (::underrunMonitorArmed && output_buffer.isEmpty()) {
    PORTB |= _BV(PB5);
  }
  audioOutput(output_buffer.read());
"@
  [IO.File]::WriteAllText($header, $source.Replace($original, $replacement))
  & $ArduinoCli compile --fqbn arduino:avr:nano:cpu=atmega328old --library $library --output-dir $OutputDirectory (Join-Path $PSScriptRoot 'wobbulator6')
  if ($LASTEXITCODE) { throw "Arduino CLI compile failed with exit code $LASTEXITCODE" }
} finally {
  $resolved = (Resolve-Path -LiteralPath $temp).Path
  if ([IO.Path]::GetDirectoryName($resolved) -eq (Resolve-Path ([IO.Path]::GetTempPath())).Path) {
    Remove-Item -LiteralPath $resolved -Recurse
  }
}
