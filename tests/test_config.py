"""Exercise the actual ESPHome validation pipeline, including final validation."""

import copy
import os
import shutil
from pathlib import Path
import subprocess
import tempfile
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
BASE = yaml.safe_load((ROOT / "tests/test-arduino-discovery.yaml").read_text())
BASE["external_components"][0]["source"]["path"] = str(ROOT / "components")


class DiscoveryConfigTest(unittest.TestCase):
    def validate(self, config, valid, message=""):
        with tempfile.TemporaryDirectory(prefix="fastcon-config-") as directory:
            path = Path(directory) / "test.yaml"
            path.write_text(yaml.safe_dump(config))
            result = subprocess.run(
                [os.environ.get("ESPHOME", "esphome"), "config", str(path)],
                text=True, capture_output=True, check=False,
            )
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode == 0, valid, output)
        if message:
            self.assertIn(message, output)

    def test_builtin_pairing_buttons(self):
        for legacy in (False, True):
            with self.subTest(legacy=legacy), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                config = copy.deepcopy(BASE)
                config.pop("button")
                if legacy:
                    config["button"] = [{
                        "platform": "template", "name": "Add light",
                        "entity_category": "config", "on_press": ["fastcon.pair_next_bulb"],
                    }]
                config["esphome"]["build_path"] = str(root / "build")
                path = root / "test.yaml"
                path.write_text(yaml.safe_dump(config))
                result = subprocess.run(
                    [os.environ.get("ESPHOME", "esphome"), "compile", "--only-generate", str(path)],
                    text=True, capture_output=True, check=False,
                )
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                source = (root / "build/src/main.cpp").read_text()
                for name in ("Add light", "Key Sweep", "Identify pending light (turns on)",
                             "Confirm visible light", "Clear Pairing"):
                    registrations = [line for line in source.splitlines()
                                     if "App.register_button(" in line and f'"{name}"' in line]
                    self.assertEqual(len(registrations), 1, registrations)
                    self.assertIn("category:config", registrations[0])
                self.assertEqual("fastcon::FastconAddLightButton" in source, not legacy)

    def test_codegen_stamps_component_checkout_revision(self):
        config = copy.deepcopy(BASE)
        revision = subprocess.check_output(
            ["git", "-C", str(ROOT / "components/fastcon"), "rev-parse", "--short", "HEAD"],
            text=True,
        ).strip()
        with tempfile.TemporaryDirectory(prefix="fastcon-revision-") as directory:
            path = Path(directory) / "test.yaml"
            config["esphome"]["build_path"] = str(Path(directory) / "build")
            path.write_text(yaml.safe_dump(config))
            result = subprocess.run(
                [os.environ.get("ESPHOME", "esphome"), "compile", "--only-generate", str(path)],
                text=True, capture_output=True, check=False,
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            main_cpp = (Path(directory) / "build/src/main.cpp").read_text()
            self.assertIn('set_revision("' + revision + '")', main_cpp)

    def test_codegen_ignores_ambient_git_dir(self):
        config = copy.deepcopy(BASE)
        revision = subprocess.check_output(
            ["git", "-C", str(ROOT / "components/fastcon"), "rev-parse", "--short", "HEAD"], text=True,
        ).strip()
        with tempfile.TemporaryDirectory(prefix="fastcon-git-env-") as directory:
            root = Path(directory)
            config["esphome"]["build_path"] = str(root / "build")
            path = root / "test.yaml"
            path.write_text(yaml.safe_dump(config))
            env = dict(os.environ, GIT_DIR=str(root / "nonexistent"))
            result = subprocess.run([os.environ.get("ESPHOME", "esphome"), "compile", "--only-generate", str(path)],
                                    text=True, capture_output=True, check=False, env=env)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn('set_revision("' + revision + '")', (root / "build/src/main.cpp").read_text())

    def test_codegen_untracked_component_in_other_repo_is_unknown(self):
        config = copy.deepcopy(BASE)
        with tempfile.TemporaryDirectory(prefix="fastcon-foreign-git-") as directory:
            root = Path(directory)
            subprocess.run(["git", "init", "-q", str(root)], check=True)
            (root / "unrelated.txt").write_text("unrelated repository\n")
            subprocess.run(["git", "-C", str(root), "add", "unrelated.txt"], check=True)
            env = dict(os.environ, GIT_AUTHOR_NAME="fixture", GIT_AUTHOR_EMAIL="fixture@example.invalid",
                       GIT_COMMITTER_NAME="fixture", GIT_COMMITTER_EMAIL="fixture@example.invalid")
            subprocess.run(["git", "-C", str(root), "commit", "-qm", "fixture"], check=True, env=env)
            shutil.copytree(ROOT / "components", root / "components", ignore=shutil.ignore_patterns("__pycache__"))
            config["external_components"][0]["source"]["path"] = str(root / "components")
            config["esphome"]["build_path"] = str(root / "build")
            path = root / "test.yaml"
            path.write_text(yaml.safe_dump(config))
            result = subprocess.run([os.environ.get("ESPHOME", "esphome"), "compile", "--only-generate", str(path)],
                                    text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn('set_revision("unknown")', (root / "build/src/main.cpp").read_text())

    def test_codegen_git_failure_falls_back_to_unknown(self):
        config = copy.deepcopy(BASE)
        with tempfile.TemporaryDirectory(prefix="fastcon-no-git-") as directory:
            root = Path(directory)
            fake_git = root / "git"
            fake_git.write_text("#!/bin/sh\nexit 1\n")
            fake_git.chmod(0o755)
            config["esphome"]["build_path"] = str(root / "build")
            path = root / "test.yaml"
            path.write_text(yaml.safe_dump(config))
            env = dict(os.environ, PATH=str(root) + os.pathsep + os.environ.get("PATH", ""))
            result = subprocess.run(
                [os.environ.get("ESPHOME", "esphome"), "compile", "--only-generate", str(path)],
                text=True, capture_output=True, check=False, env=env,
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn('set_revision("unknown")', (root / "build/src/main.cpp").read_text())

    def test_example_with_placeholder_secrets(self):
        result = subprocess.run(
            [os.environ.get("ESPHOME", "esphome"), "config", str(ROOT / "examples/auto-discovery.yaml")],
            text=True, capture_output=True, check=False,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_concrete_config_rejects_foreign_key(self):
        config = copy.deepcopy(BASE)
        del config["fastcon"]["discovery"]
        for entry in config["light"]:
            entry["light_id"] = entry.pop("slot")
            entry.pop("linked", None)
        config["fastcon"]["mesh_key"] = "abcdefab"
        self.validate(config, False, "ASCII digits")

    def test_set_key_rejects_foreign_but_import_accepts(self):
        config = copy.deepcopy(BASE)
        config["button"][0]["on_press"][0]["fastcon.set_mesh_key"]["mesh_key"] = "abcdefab"
        self.validate(config, False, "ASCII digits")
        config["button"][0]["on_press"][0]["fastcon.set_mesh_key"]["mesh_key"] = "31323334"
        config["button"][3]["on_press"][0]["fastcon.import_mesh"]["mesh_key"] = "abcdefab"
        self.validate(config, True)

    def test_mesh_key_space_and_omission(self):
        config = copy.deepcopy(BASE)
        del config["fastcon"]["mesh_key"]
        self.validate(config, True)
        del config["fastcon"]["discovery"]
        for entry in config["light"]:
            entry["light_id"] = entry.pop("slot")
            entry.pop("linked", None)
        config["fastcon"]["mesh_key"] = "31323334"
        self.validate(config, True)
        config["fastcon"]["mesh_key"] = "abcdefab"
        self.validate(config, False)

    def test_defaults(self):
        config = copy.deepcopy(BASE)
        del config["fastcon"]["discovery"]
        self.validate(config, True)

    def test_all_existing_options(self):
        config = copy.deepcopy(BASE)
        config["fastcon"].update({
            "adv_interval_min": 32, "adv_interval_max": 64,
            "adv_duration": 100, "adv_gap": 20, "max_queue_size": 2,
            "repeat_count": 5, "tx_power": 9,
        })
        self.validate(config, True)

    def test_minimum_queue_size_required_for_group_scenes(self):
        config = copy.deepcopy(BASE)
        config["fastcon"]["max_queue_size"] = 1
        self.validate(config, False, "max_queue_size must be at least 2")
        config["fastcon"]["max_queue_size"] = 2
        self.validate(config, True)

    def test_ranges(self):
        for field, value in (("max_lights", 0), ("max_lights", 17),
                             ("scan_timeout_s", 0), ("scan_timeout_s", 601)):
            with self.subTest(field=field, value=value):
                config = copy.deepcopy(BASE)
                config["fastcon"]["discovery"][field] = value
                self.validate(config, False)

    def test_slot_bounds_and_duplicates(self):
        for slot in (0, 5, 17, 2):
            with self.subTest(slot=slot):
                config = copy.deepcopy(BASE)
                config["light"][0]["slot"] = slot
                self.validate(config, False)

    def test_slot_is_exclusive(self):
        for field in ("light_id", "group_id"):
            with self.subTest(field=field):
                config = copy.deepcopy(BASE)
                config["light"][0][field] = 1
                self.validate(config, False)

    def test_explicit_mesh_key_requires_eight_hex_digits(self):
        for key in ("-0000001", "0x123456", "1234_567"):
            with self.subTest(key=key):
                config = copy.deepcopy(BASE)
                config["fastcon"]["mesh_key"] = key
                del config["fastcon"]["discovery"]
                for entry in config["light"]:
                    entry["light_id"] = entry.pop("slot")
                    entry.pop("linked", None)
                self.validate(config, False, "8 hex digits")

        config = copy.deepcopy(BASE)
        del config["fastcon"]["discovery"]
        for entry in config["light"]:
            entry["light_id"] = entry.pop("slot")
            entry.pop("linked", None)
        config["fastcon"]["mesh_key"] = "31323334"
        self.validate(config, True)

        config["fastcon"]["mesh_key"] = "31 32 33 34"
        self.validate(config, True)

    def test_explicit_key_does_not_enable_discovery(self):
        config = copy.deepcopy(BASE)
        config["fastcon"]["mesh_key"] = "31323334"
        self.validate(config, False, "discovery requires mesh_key: auto")
        del config["fastcon"]["discovery"]
        self.validate(config, False, "slot requires a controller with mesh_key: auto")
        for entry in config["light"]:
            entry["light_id"] = entry.pop("slot")
            entry.pop("linked", None)
        self.validate(config, True)

    def test_continuous_scanning_is_rejected(self):
        config = copy.deepcopy(BASE)
        config["esp32_ble_tracker"]["scan_parameters"]["continuous"] = True
        self.validate(config, False, "continuous: false")

    def test_missing_tracker_is_rejected(self):
        config = copy.deepcopy(BASE)
        del config["esp32_ble_tracker"]
        self.validate(config, False)

    def test_slot_group_members(self):
        config = copy.deepcopy(BASE)
        config["light"][0]["id"] = "first_slot"
        config["light"].append({
            "platform": "fastcon", "name": "Slot group", "group_id": 1,
            "members": ["first_slot"],
        })
        self.validate(config, True)

    def test_linked_sensor_configuration(self):
        config = copy.deepcopy(BASE)
        config["light"][0]["linked"] = {"name": "Fastcon 1 Linked"}
        self.validate(config, True)

    def test_linked_default_name(self):
        config = copy.deepcopy(BASE)
        config["light"][0].pop("linked")
        self.validate(config, True, "Fastcon 1 Linked")

    def test_linked_rejects_explicit_light(self):
        config = copy.deepcopy(BASE)
        config["light"][0]["light_id"] = config["light"][0].pop("slot")
        self.validate(config, False, "linked requires a discovery slot")

    def test_pairing_action_defaults(self):
        config = copy.deepcopy(BASE)
        self.validate(config, True, "fastcon.pair_next_bulb")

    def test_select_pairing_candidate_action(self):
        config = copy.deepcopy(BASE)
        config["button"][1]["on_press"] = [{"fastcon.select_pairing_candidate": {"index": 3}}]
        self.validate(config, True)
        for index in (0, 17):
            config["button"][1]["on_press"] = [{"fastcon.select_pairing_candidate": {"index": index}}]
            self.validate(config, False)

    def test_pairing_action_controller_id(self):
        config = copy.deepcopy(BASE)
        config["fastcon"]["id"] = "my_bridge"
        for entry in config["light"]:
            entry["controller_id"] = "my_bridge"
        for button in config["button"][1:]:
            action, options = next(iter(button["on_press"][0].items())) if isinstance(button["on_press"][0], dict) else (button["on_press"][0], {})
            button["on_press"][0] = {action: {**(options or {}), "id": "my_bridge"}}
        self.validate(config, True)

    def test_pairing_action_rejects_unknown_options(self):
        for action in ("fastcon.pair_next_bulb", "fastcon.retry_pending"):
            config = copy.deepcopy(BASE)
            config["button"][1]["on_press"] = [{action: {"mesh_key": "31323334"}}]
            self.validate(config, False)

    def test_action_key_is_validated(self):
        for key in ("1234567g", "-1234567", "+1234567", "123_5678"):
            with self.subTest(key=key):
                config = copy.deepcopy(BASE)
                config["button"][0]["on_press"][0]["fastcon.set_mesh_key"]["mesh_key"] = key
                self.validate(config, False)



    def test_import_default_action(self):
        self.validate(copy.deepcopy(BASE), True, "fastcon.import_mesh")

    def test_import_requires_deliberate_replacement(self):
        for replacement in (None, False):
            config = copy.deepcopy(BASE)
            options = config["button"][3]["on_press"][0]["fastcon.import_mesh"]
            if replacement is None:
                del options["replace_existing"]
            else:
                options["replace_existing"] = replacement
            self.validate(config, False)

    def test_import_mapping_validation(self):
        for ids in ([1, 1], [256], [-1], list(range(1, 18))):
            config = copy.deepcopy(BASE)
            config["button"][3]["on_press"][0]["fastcon.import_mesh"]["light_ids"] = ids
            self.validate(config, False)

    def test_import_unknown_ids(self):
        for ids in ([], [0, 2, 0, 4]):
            config = copy.deepcopy(BASE)
            config["button"][3]["on_press"][0]["fastcon.import_mesh"]["light_ids"] = ids
            self.validate(config, True)

    def test_import_strict_key(self):
        for key in ("1234_567", "-0000001", "3132333g"):
            config = copy.deepcopy(BASE)
            config["button"][3]["on_press"][0]["fastcon.import_mesh"]["mesh_key"] = key
            self.validate(config, False, "eight hexadecimal")

    def test_identify_requires_warning_acknowledgement(self):
        for acknowledgement in (None, False):
            config = copy.deepcopy(BASE)
            options = config["button"][4]["on_press"][0]["fastcon.identify"]
            if acknowledgement is None:
                del options["acknowledge_light_on"]
            else:
                options["acknowledge_light_on"] = acknowledgement
            self.validate(config, False)

    def test_identify_address_bounds(self):
        for number in (0, 256, -1):
            config = copy.deepcopy(BASE)
            config["button"][4]["on_press"][0]["fastcon.identify"]["light_id"] = number
            self.validate(config, False)

    def test_identify_manual_confirmation(self):
        self.validate(copy.deepcopy(BASE), True, "confirm_visible: true")


if __name__ == "__main__":
    unittest.main()
