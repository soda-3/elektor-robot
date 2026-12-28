"""Run once on the trusted development machine, from the repository root."""
from pathlib import Path
import os, re, subprocess
os.umask(0o077)
cfg = Path("sdkconfig")
text = cfg.read_text()
for line in ['CONFIG_IDF_TARGET="esp32s3"', 'CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y',
             'CONFIG_PARTITION_TABLE_OFFSET=0x8000','CONFIG_HTTPD_WS_SUPPORT=y']:
    if line not in text.splitlines():
        raise SystemExit("Review configuration first. Expected " + line)
private = Path.home()/".config"/"elektor"/"release.pem"
public = Path("components/robot_ota/release_public.pem")
if Path.cwd().resolve() in private.resolve().parents:
    raise SystemExit("Keep private keys outside the repository")
if not private.exists():
    if public.exists():
        raise SystemExit("Restore the original private signing key on the signing host. Never replace it silently.")
    private.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    subprocess.run(["openssl","genpkey","-algorithm","EC","-pkeyopt","ec_paramgen_curve:prime256v1","-out",private],check=True)
pub = subprocess.check_output(["openssl","pkey","-in",private,"-pubout"])
if public.exists() and public.read_bytes()!=pub:
    raise SystemExit("Public key mismatch")
public.write_bytes(pub)
public.chmod(0o644)
options = dict(PARTITION_TABLE_SINGLE_APP=None,PARTITION_TABLE_SINGLE_APP_LARGE=None,
    PARTITION_TABLE_TWO_OTA=None,PARTITION_TABLE_TWO_OTA_LARGE=None,PARTITION_TABLE_CUSTOM="y",
    PARTITION_TABLE_CUSTOM_FILENAME='"partitions_ota.csv"',PARTITION_TABLE_FILENAME='"partitions_ota.csv"',
    BOOTLOADER_APP_ROLLBACK_ENABLE="y",APP_ROLLBACK_ENABLE="y",MBEDTLS_CERTIFICATE_BUNDLE="y",
    MBEDTLS_CERTIFICATE_BUNDLE_DEFAULT_FULL="y",MBEDTLS_CERTIFICATE_BUNDLE_DEFAULT_CMN=None,
    MBEDTLS_CERTIFICATE_BUNDLE_DEFAULT_NONE=None,ESP_MAIN_TASK_STACK_SIZE="6144")
for key,value in options.items():
    name="CONFIG_"+key
    line=name+"="+value if value else "# "+name+" is not set"
    text,n=re.subn(r"^(?:# )?"+name+r"(?:=.*| is not set)$",line,text,flags=re.M)
    if not n: text=text.rstrip()+"\n"+line+"\n"
cfg.write_text(text)
print("Configured OTA. Keep this signing key private and backed up:",private)
