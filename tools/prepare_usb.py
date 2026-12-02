"""Stage the pinned libusb C sources for either CMake or cgo, without the network."""
from hashlib import sha256
import io
from pathlib import Path
import sys
import tarfile

ROOT = Path(__file__).resolve().parents[1]
HASH = "fea36f34f9156400209595e300840767ab1a385ede1dc7ee893015aea9c6dbaf"
FILES = {
    "": "core descriptor hotplug io strerror sync".split(),
    "windows": "os/events_windows os/threads_windows os/windows_common os/windows_usbdk os/windows_winusb os/windows_hotplug".split(),
    "linux": "os/events_posix os/threads_posix os/linux_usbfs os/linux_netlink".split(),
}


def stage(target):
    blob = (ROOT / "third_party/libusb-1.0.30.tar.bz2").read_bytes()
    if sha256(blob).hexdigest() != HASH:
        raise ValueError("libusb source archive checksum mismatch")
    include = {name + ".c" for group in FILES.values() for name in group}
    found = set()
    with tarfile.open(fileobj=io.BytesIO(blob)) as tar:
        for entry in tar:
            if not entry.isfile() or not entry.name.startswith("libusb-1.0.30/libusb/"):
                continue
            name = entry.name[len("libusb-1.0.30/libusb/"):]
            if not (name.endswith(".h") or name in include):
                continue
            if Path(name).is_absolute() or ".." in Path(name).parts:
                raise ValueError(name)
            dst = target / "usb" / name
            dst.parent.mkdir(exist_ok=True, parents=True)
            dst.write_bytes(tar.extractfile(entry).read())
            found.add(name)
    if include - found:
        raise ValueError(f"Missing libusb files: {include - found}")
    (target / "usb/config.h").write_bytes((ROOT / "third_party/libusb_config.h").read_bytes())


if __name__ == "__main__":
    stage(Path(sys.argv[1]))
