# SPDX-License-Identifier: MulanPSL-2.0
import tomllib
import unittest
from pathlib import Path

try:
    import yaml
except ImportError:  # pragma: no cover - optional in minimal SDK-only test environments
    yaml = None

ROOT = Path(__file__).resolve().parents[1]


@unittest.skipIf(yaml is None, "PyYAML is not installed; provider runtime requires it via robonix-api")
class ManifestTest(unittest.TestCase):
    def test_standard_and_local_contracts_are_declared(self) -> None:
        manifest = yaml.safe_load((ROOT / "package_manifest.yaml").read_text(encoding="utf-8"))
        self.assertEqual(manifest["manifestVersion"], 1)
        self.assertEqual(manifest["package"]["name"], "robonix.primitive.xiuos.arm")
        declared = {item["name"]: item for item in manifest["capabilities"]}
        self.assertEqual(
            set(declared),
            {
                "robonix/primitive/arm/joint_states",
                "robonix/primitive/arm/end_pose",
                "robonix/primitive/arm/joint_command",
                "robonix/primitive/arm/pos_command",
                "robonix/primitive/arm/enable",
                "robonix/primitive/arm/stop",
                "robonix/primitive/arm/status",
            },
        )
        self.assertTrue(all(item["transport"] == "grpc" for item in declared.values()))

    def test_local_contracts_reference_existing_toml_and_idl(self) -> None:
        manifest = yaml.safe_load((ROOT / "package_manifest.yaml").read_text(encoding="utf-8"))
        for capability in manifest["capabilities"]:
            contract_path = capability.get("path")
            if contract_path is None:
                continue
            path = ROOT / contract_path
            self.assertTrue(path.is_file(), path)
            contract = tomllib.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(contract["contract"]["id"], capability["name"])
            self.assertEqual(contract["mode"]["type"], "rpc")
            self.assertTrue((ROOT / "capabilities/lib" / contract["contract"]["idl"]).is_file())

    def test_config_spec_conforms_to_strict_field_whitelist(self) -> None:
        spec = yaml.safe_load((ROOT / "config.spec").read_text(encoding="utf-8"))
        self.assertEqual(spec["specVersion"], 1)
        self.assertEqual(spec["required"], ["sdk_config"])
        self.assertLessEqual(
            set(spec), {"specVersion", "description", "properties", "required"}
        )
        allowed = {
            "type", "description", "default", "enum", "minimum", "maximum",
            "items", "properties", "required", "x-secret", "x-group", "x-provider",
        }
        for name, prop in spec["properties"].items():
            self.assertLessEqual(set(prop), allowed, name)
            self.assertIn("type", prop)


if __name__ == "__main__":
    unittest.main()
