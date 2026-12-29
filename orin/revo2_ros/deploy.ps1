param([ValidateSet("mock","read-only","control")][string]$Mode="read-only")
$ErrorActionPreference="Stop"
$root=(Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$tag="rua-revo2-"+[guid]::NewGuid().ToString("N")
$dir=Join-Path ([IO.Path]::GetTempPath()) $tag
New-Item -ItemType Directory -Path "$dir\lib\aarch64" -Force | Out-Null
foreach($name in "node.py","console.py","wire.py","worker.py","test_mock.py","udp.xml","run.sh"){
    $src=Join-Path $PSScriptRoot $name
    [IO.File]::WriteAllText((Join-Path $dir $name),[IO.File]::ReadAllText($src).Replace("`r`n","`n"),[Text.UTF8Encoding]::new($false))
}
foreach($name in "revo_pair","revo_live_device","hand_motion"){
    Copy-Item -LiteralPath "$root\client\$name.py" -Destination $dir
}
foreach($side in "left","right"){
    Copy-Item -LiteralPath "$root\assets\office\deps\brain\revo2_system\urdf\revo2_$side.urdf" -Destination $dir
}
tar -czf "$dir.tar.gz" -C $dir .
if ($LASTEXITCODE) { throw "Packaging failed" }
scp -q "$dir.tar.gz" "G1:$tag.tar.gz"
if ($LASTEXITCODE) { throw "Upload failed" }
ssh -T -o BatchMode=yes G1 "mkdir -m 700 $tag && cd $tag && tar xzmf ../$tag.tar.gz && bash run.sh $Mode"
if ($LASTEXITCODE) { throw "Launch failed. Check for an existing container or serial port owner." }
Write-Output "G1 deployment directory ~/$tag"
