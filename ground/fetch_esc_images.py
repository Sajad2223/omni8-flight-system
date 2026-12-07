"""Fetch and verify NXP's documented AM32 image pair for a factory programming trial."""
import hashlib
import os
import tempfile
from pathlib import Path
from urllib.request import urlopen

STAGING = Path(__file__).resolve().parents[1] / "tmp" / "firmware"
RELEASES = "https://github.com/am32-firmware"
IMAGES = [
    ("AM32-bootloader/releases/download/v18.0.0/AM32_A153_BOOTLOADER_PB2_V18.hex",
     "66f576a16a0c50a263abdfa1aa3608bd0f2125448827b034492dfc7336d5c1ba"),
    ("AM32/releases/download/v2.20/AM32_FRDM_A153_2.20.hex",
     "4778cff243b07896bbb511ba5e734d723a8521fd83a92e9441201d658e006fb2"),
]


def main():
    STAGING.mkdir(parents=True, exist_ok=True)
    for asset, expected in IMAGES:
        destination = STAGING / asset.rsplit("/", 1)[1]
        if destination.exists() and hashlib.sha256(destination.read_bytes()).hexdigest() == expected:
            print(f"Verified {destination.name} in {STAGING}")
            continue
        with urlopen(f"{RELEASES}/{asset}", timeout=30) as response:
            data = response.read()
        if hashlib.sha256(data).hexdigest() != expected:
            raise ValueError(f"Unexpected SHA-256 for {destination.name}")
        with tempfile.NamedTemporaryFile(dir=STAGING, delete=False) as staged:
            staged.write(data)
        os.replace(staged.name, destination)
        print(f"Verified {destination.name} in {STAGING}")


if __name__ == "__main__":
    main()
