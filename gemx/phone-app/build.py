"""Build the native APK with an installed Android SDK and a local signing key."""
from pathlib import Path
import os
import subprocess
import zipfile
root=Path(__file__).resolve().parent
sdk_setting=os.environ.get('ANDROID_HOME') or os.environ.get('ANDROID_SDK_ROOT')
if not sdk_setting:raise SystemExit('Set ANDROID_HOME to the Android SDK directory.')
sdk=Path(sdk_setting)
tools=sdk/'build-tools'/os.environ.get('ANDROID_BUILD_TOOLS','34.0.0')
android=sdk/'platforms/android-34/android.jar'
build=root/'build'
for name in ('classes','dex'):(build/name).mkdir(parents=True,exist_ok=True)

def run(*args):subprocess.run([str(value) for value in args],check=True)

run('java','com.sun.tools.javac.Main','-source','8','-target','8','-classpath',android,'-d',build/'classes',*root.glob('src/**/*.java'))
with zipfile.ZipFile(build/'classes.jar','w') as archive:
    for file in (build/'classes').rglob('*.class'):archive.write(file,file.relative_to(build/'classes'))
d8=Path(os.environ.get('ANDROID_D8_JAR',str(tools/'lib/d8.jar')))
run('java','-cp',d8,'com.android.tools.r8.D8','--min-api','26','--lib',android,'--output',build/'dex',build/'classes.jar')
run(tools/'aapt','package','-f','-M',root/'AndroidManifest.xml','-I',android,'-F',build/'unsigned.apk')
with zipfile.ZipFile(build/'unsigned.apk','a') as archive:
    for file in (build/'dex').glob('*.dex'):archive.write(file,file.name)
run(tools/'zipalign','-f','4',build/'unsigned.apk',build/'aligned.apk')
keystore=Path(os.environ.get('ANDROID_KEYSTORE',str(Path.home()/'.android/debug.keystore')))
if not keystore.exists():
    keystore.parent.mkdir(parents=True,exist_ok=True)
    run('keytool','-genkeypair','-keystore',keystore,'-storepass','android','-alias','androiddebugkey','-keypass','android','-keyalg','RSA','-keysize','2048','-validity','10000','-dname','CN=Android Debug,O=Android,C=US')
run(tools/'apksigner','sign','--ks',keystore,'--ks-pass','env:ANDROID_KEYSTORE_PASSWORD','--out',root/'GEM-X动作重建.apk',build/'aligned.apk') if os.environ.get('ANDROID_KEYSTORE_PASSWORD') else run(tools/'apksigner','sign','--ks',keystore,'--ks-pass','pass:android','--out',root/'GEM-X动作重建.apk',build/'aligned.apk')
run(tools/'apksigner','verify',root/'GEM-X动作重建.apk')
