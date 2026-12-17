"""Write the JSON manifest describing a release's firmware image.

The manifest is attached to each GitHub release as manifest.json, so the
latest one is always at:
https://github.com/<repo>/releases/latest/download/manifest.json

It uses the format of ESPHome's http_request update manifest, so updaters
can find the latest version, where to download it and how to check it
without querying the GitHub API.
"""

import argparse
import hashlib
import json
import sys
from pathlib import Path

NAME = "emon32 firmware"
CHIP_FAMILY = "SAMD21"


def build_manifest(image: Path, version: str, repo: str) -> dict:
    data = image.read_bytes()
    base = f"https://github.com/{repo}/releases"
    return {
        "name": NAME,
        "version": version,
        "builds": [
            {
                "chipFamily": CHIP_FAMILY,
                "ota": {
                    "path": f"{base}/download/{version}/{image.name}",
                    "md5": hashlib.md5(data).hexdigest(),
                    "sha256": hashlib.sha256(data).hexdigest(),
                    "size": len(data),
                    "release_url": f"{base}/tag/{version}",
                },
            }
        ],
    }


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("image", type=Path, help="firmware .bin of the release")
    parser.add_argument("--version", required=True, help="release tag, e.g. v1.2.0")
    parser.add_argument("--repo", required=True, help="GitHub repository, owner/name")
    args = parser.parse_args(argv)

    json.dump(build_manifest(args.image, args.version, args.repo), sys.stdout, indent=2)
    sys.stdout.write("\n")


if __name__ == "__main__":
    main()
