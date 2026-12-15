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
  // Keep the last PWM duty and leave the read index alone until a sample arrives.
  if (output_buffer.isEmpty()) {
    if (::underrunMonitorArmed) PORTB |= _BV(PB5);
    return;
  }
  audioOutput(output_buffer.read());
"@
  [IO.File]::WriteAllText($header, $source.Replace($original, $replacement))
  $bufferHeader = Join-Path $library 'CircularBuffer.h'
  $buffer = [IO.File]::ReadAllText($bufferHeader).Replace("`r`n", "`n")
  $wrap = "`t`tend++;`n`t`tif (end == 0) e_msb ^= 1;"
  if ($buffer.IndexOf($wrap) -lt 0 -or $buffer.IndexOf($wrap) -ne $buffer.LastIndexOf($wrap)) {
    throw 'Expected exactly one Mozzi 256-entry queue wrap'
  }
  $atomicWrap = @"
    const uint8_t next = end + 1;
    if (next) {
      end = next;
    } else {
      ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        end = 0;
        e_msb ^= 1;
      }
    }
"@
  [IO.File]::WriteAllText($bufferHeader, "#include <util/atomic.h>`n" + $buffer.Replace($wrap, $atomicWrap))
  & $ArduinoCli compile --fqbn arduino:avr:nano:cpu=atmega328old --library $library --output-dir $OutputDirectory (Join-Path $PSScriptRoot 'wobbulator6')
  if ($LASTEXITCODE) { throw "Arduino CLI compile failed with exit code $LASTEXITCODE" }
} finally {
  $resolved = (Resolve-Path -LiteralPath $temp).Path
  if ([IO.Path]::GetDirectoryName($resolved) -eq (Resolve-Path ([IO.Path]::GetTempPath())).Path) {
    Remove-Item -LiteralPath $resolved -Recurse
  }
}
