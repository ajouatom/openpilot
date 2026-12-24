param(
  [Parameter(Mandatory=$true)][string]$Serial,
  [Parameter(Mandatory=$true)][string]$Apk,
  [Parameter(Mandatory=$true)][string]$DebugKeystore,
  [string]$UpgradeFrom,
  [string]$Sdk = "$env:LOCALAPPDATA\Android\Sdk",
  [string]$Jdk = 'C:/Program Files/Java/jdk-23'
)
$ErrorActionPreference='Stop'
if ($Serial -notmatch '^emulator-\d+$') { throw 'This destructive test-storage fixture only runs on an emulator.' }
$build = Join-Path $PSScriptRoot ('build/files-' + [Guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Force "$build/classes","$build/dex" | Out-Null
$bin=Join-Path $Sdk 'build-tools/35.0.0'
$platform=Join-Path $Sdk 'platforms/android-36/android.jar'
$adb=Join-Path $Sdk 'platform-tools/adb.exe'
if ((& $adb -s $Serial shell getprop sys.boot_completed).Trim() -ne '1') { throw 'Wait for the emulator to finish booting before running instrumentation.' }
function Check([string]$step) { if ($LASTEXITCODE -ne 0) { throw "$step failed" } }
$manifest=@'
<manifest xmlns:android="http://schemas.android.com/apk/res/android" package="me.shind0.carrotweb.filestest">
<uses-sdk android:minSdkVersion="26" android:targetSdkVersion="36" />
<application android:label="CarrotAssist recovery test" />
<instrumentation android:name="me.shind0.carrotweb.FilesInstrumentation" android:targetPackage="me.shind0.carrotweb" />
</manifest>
'@
[IO.File]::WriteAllText("$build/AndroidManifest.xml",$manifest)
$sources=@(Get-ChildItem -LiteralPath (Join-Path $PSScriptRoot 'src') -Filter '*.java' -Recurse | ForEach-Object FullName)
# Only package the instrumentation. App classes must come from the installed APK.
& "$Jdk/bin/javac.exe" -source 8 -target 8 -encoding UTF-8 -bootclasspath "$platform;$bin/core-lambda-stubs.jar" -d "$build/app" @sources
Check 'Compile app classpath'
& "$Jdk/bin/javac.exe" -source 8 -target 8 -encoding UTF-8 -bootclasspath "$platform;$bin/core-lambda-stubs.jar" -classpath "$build/app" -d "$build/classes" "$PSScriptRoot/tests/FilesInstrumentation.java"
Check 'Compile instrumentation'
& "$Jdk/bin/jar.exe" cf "$build/classes.jar" -C "$build/classes" .
Check 'Package test classes'
& "$bin/d8.bat" --lib $platform --classpath "$build/app" --min-api 26 --output "$build/dex" "$build/classes.jar"
Check 'Dex tests'
& "$bin/aapt2.exe" link -I $platform --manifest "$build/AndroidManifest.xml" -o "$build/unsigned.apk"
Check 'Test APK'
& "$Jdk/bin/jar.exe" uf "$build/unsigned.apk" -C "$build/dex" classes.dex
$modules = Join-Path $PSScriptRoot '../../openpilot/selfdrive/carrot/webapp/web/apps/web/node_modules'
$vendors = (Get-Content "$modules/qrcode-generator/qrcode.js" -Raw) + "`n" + (Get-Content "$modules/jsqr/dist/jsQR.js" -Raw)
New-Item -ItemType Directory -Force "$build/assets" | Out-Null
[IO.File]::WriteAllText("$build/assets/vendors.js",$vendors)
& "$Jdk/bin/jar.exe" uf "$build/unsigned.apk" -C $build assets
Check 'Add QR test fixtures'
Check 'Add tests'
& "$bin/zipalign.exe" -f -p 4 "$build/unsigned.apk" "$build/aligned.apk"
Check 'Align tests'
& "$bin/apksigner.bat" sign --ks $DebugKeystore --ks-key-alias androiddebugkey --ks-pass pass:android --out "$build/test.apk" "$build/aligned.apk"
Check 'Sign tests'
if ($UpgradeFrom) {
  & $adb -s $Serial install -r $UpgradeFrom
  Check 'Install previous release'
}
else {
  & $adb -s $Serial install -r $Apk
  Check 'Install target'
}
& $adb -s $Serial install -r "$build/test.apk"
Check 'Install instrumentation'
if ($UpgradeFrom) {
  $seed=& $adb -s $Serial shell am instrument -w -e upgrade seed me.shind0.carrotweb.filestest/me.shind0.carrotweb.FilesInstrumentation
  $seed
  if ("$seed" -notmatch 'Upgrade storage seed passed') { throw 'Upgrade storage seeding failed' }
  $before=& $adb -s $Serial shell am instrument -w -e upgrade check me.shind0.carrotweb.filestest/me.shind0.carrotweb.FilesInstrumentation
  if ("$before" -notmatch 'Upgrade storage check passed') { throw 'Storage not persisted before upgrade' }
  & $adb -s $Serial install -r $Apk
  Check 'Upgrade APK without clearing app data'
  $verify=& $adb -s $Serial shell am instrument -w -e upgrade check me.shind0.carrotweb.filestest/me.shind0.carrotweb.FilesInstrumentation
  $verify
  if ("$verify" -notmatch 'Upgrade storage check passed') { throw 'Upgrade storage preservation failed' }
}
$result=& $adb -s $Serial shell am instrument -w me.shind0.carrotweb.filestest/me.shind0.carrotweb.FilesInstrumentation
$result
if ($LASTEXITCODE -ne 0 -or "$result" -notmatch 'File/QR WebView checks passed:') { throw 'WebView file/QR test failed' }
