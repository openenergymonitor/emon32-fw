import hashlib
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "scripts"))

import release_manifest


class ReleaseManifestTest(unittest.TestCase):
    def test_manifest_describes_the_image(self):
        content = b"\x00\x80\x00\x20firmware"
        with tempfile.TemporaryDirectory() as tmp:
            image = Path(tmp) / "emon32-v1.2.0-062c777.bin"
            image.write_bytes(content)

            manifest = release_manifest.build_manifest(
                image, "v1.2.0", "openenergymonitor/emon32-fw"
            )

        self.assertEqual(manifest["name"], "emon32 firmware")
        self.assertEqual(manifest["version"], "v1.2.0")
        self.assertEqual(len(manifest["builds"]), 1)
        build = manifest["builds"][0]
        self.assertEqual(build["chipFamily"], "SAMD21")
        self.assertEqual(
            build["ota"],
            {
                "path": "https://github.com/openenergymonitor/emon32-fw/releases/"
                "download/v1.2.0/emon32-v1.2.0-062c777.bin",
                "md5": hashlib.md5(content).hexdigest(),
                "sha256": hashlib.sha256(content).hexdigest(),
                "size": len(content),
                "release_url": "https://github.com/openenergymonitor/emon32-fw/"
                "releases/tag/v1.2.0",
            },
        )


if __name__ == "__main__":
    unittest.main()
