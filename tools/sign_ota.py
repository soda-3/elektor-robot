"""Sign a built ESP32-S3 application. Called by the release job."""
from pathlib import Path
import hashlib, re, struct, subprocess, sys
version, key = sys.argv[1:]
image = Path("build/elektor_robot.bin").read_bytes()
def field(offset):
    return image[offset:offset+32].split(b'\0')[0].decode()
if not re.fullmatch(r"(?:0|[1-9][0-9]{0,3})(?:\.(?:0|[1-9][0-9]{0,3})){2}",version):
    raise SystemExit("Expected a stable version such as 0.2.0")
if not (256 <= len(image) <= 0x300000 and image[0]==0xe9 and image[12:14]==b'\x09\0'
        and field(48)==version and field(80)=="elektor_robot"):
    raise SystemExit("Incorrect application, chip, version or size")
public=Path("components/robot_ota/release_public.pem")
if subprocess.check_output(["openssl","pkey","-in",key,"-pubout"])!=public.read_bytes():
    raise SystemExit("Signing key does not match device key")
# Signed 64-byte envelope, followed by the DER signature and zero padding.
meta=struct.pack("<12s16sI32s",b"ELK-S3-OTA1",version.encode(),len(image),hashlib.sha256(image).digest())
sig=subprocess.check_output(["openssl","dgst","-sha256","-sign",key],input=meta)
if not 8<=len(sig)<=72: raise SystemExit("Expected P-256")
header=(meta+bytes([len(sig)])+sig).ljust(144,b'\0')
Path("elektor.hdr").write_bytes(header)
Path("elektor.ota").write_bytes(header+image)
