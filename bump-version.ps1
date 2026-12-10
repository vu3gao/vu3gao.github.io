# Run this before every upload:  powershell -ExecutionPolicy Bypass -File .\bump-version.ps1
# It writes a new version into version.json and into every .html page in this folder.
# A visitor whose browser still holds an old copy of a page compares it with version.json
# and loads the new page automatically.
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$ver  = Get-Date -Format 'yyyyMMdd-HHmm'

$block = @'
<!-- freshness -->
<meta http-equiv="Cache-Control" content="no-cache, must-revalidate">
<meta http-equiv="Pragma" content="no-cache">
<meta http-equiv="Expires" content="0">
<meta name="site-version" content="{VER}">
<script>
(function(){try{
  var m=document.querySelector('meta[name="site-version"]'),mine=m&&m.content;
  if(!mine||location.protocol==='file:')return;
  fetch('version.json?t='+Date.now(),{cache:'no-store'}).then(function(r){return r.ok?r.json():null}).then(function(j){
    if(!j||!j.v||j.v===mine)return;
    var k='sv-'+j.v;if(sessionStorage.getItem(k))return;
    sessionStorage.setItem(k,'1');
    var u=new URL(location.href);u.searchParams.set('v',j.v);location.replace(u.href);
  }).catch(function(){});
}catch(e){}})();
</script>
<!-- /freshness -->
'@

$utf8 = New-Object System.Text.UTF8Encoding($false)
Get-ChildItem -Path $root -Filter *.html | ForEach-Object {
  $t  = [IO.File]::ReadAllText($_.FullName)
  $nl = if ($t.Contains("`r`n")) { "`r`n" } else { "`n" }
  $b  = ($block.Replace('{VER}', $ver)) -replace "`r?`n", $nl
  if ($t -match '(?s)<!-- freshness -->.*?<!-- /freshness -->') {
    $t = [regex]::Replace($t, '(?s)<!-- freshness -->.*?<!-- /freshness -->', { param($m) $b })
  } else {
    $t = [regex]::Replace($t, '(<meta charset="UTF-8">)', { param($m) $m.Groups[1].Value + $nl + $b }, 'IgnoreCase')
  }
  [IO.File]::WriteAllText($_.FullName, $t, $utf8)
  Write-Host ("stamped " + $_.Name)
}
[IO.File]::WriteAllText((Join-Path $root 'version.json'), ('{"v":"' + $ver + '"}'), $utf8)
Write-Host ("version " + $ver)
