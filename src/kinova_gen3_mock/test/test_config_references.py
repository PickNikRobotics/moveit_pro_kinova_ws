#!/usr/bin/env python3

# Copyright 2026 PickNik Inc.
# All rights reserved.
#
# Unauthorized copying of this code base via any medium is strictly prohibited.
# Proprietary and confidential.

"""Tests that every file a robot config references actually exists.

MoveIt Pro resolves a config's {package, path} pairs with
os.path.join(get_package_share_directory(package), path) and no fallback
search, so a pair naming a file that does not exist raises at Agent bringup
rather than at build time. Inheritance makes this easy to get wrong: a child
config that overrides only the `package` half of an inherited pair silently
points at a path that exists in the parent but not in the child.

These tests walk the based_on_package chain and assert each resolved pair
resolves, and that every controller named in controllers_*_at_startup has both a
type declaration and a parameter block in the resolved ros2_control manifest.

Resolution uses the real `merge` from moveit_studio_utils_py.system_config rather
than a local reimplementation. That matters: `merge` treats a list of single-key
dicts (how urdf_params is written) as a per-key merge that appends unmatched
entries, but replaces a list of strings (how controllers_*_at_startup is written)
wholesale. A hand-rolled deep merge gets one or both of those wrong, and would
make these tests agree with each other while disagreeing with the Agent.
"""

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml
from moveit_studio_utils_py.system_config import merge

SRC_DIR = Path(__file__).resolve().parents[2]

# Controllers that need no top-level parameter block in the manifest.
CONTROLLERS_WITHOUT_PARAMETER_BLOCK = frozenset(
    {"joint_state_broadcaster", "fault_controller"}
)

# Content directories that are knowingly unreachable, mapped to the directories
# expected to be flagged. Compared for equality, not membership, so an entry that
# stops being true fails the test instead of quietly masking a regression. See
# the Known gaps section of the workspace README.
KNOWN_UNREACHABLE_CONTENT: dict[str, frozenset[str]] = {}


def _discover_packages(*, submodules: bool) -> dict[str, Path]:
    """Map package name to directory, for either first-party or submodule packages."""
    packages = {}
    for manifest in SRC_DIR.rglob("package.xml"):
        if ("external_dependencies" in manifest.parts) != submodules:
            continue
        match = re.search(
            r"<name>\s*([^<\s]+)\s*</name>", manifest.read_text(encoding="utf-8")
        )
        if match:
            packages[match.group(1)] = manifest.parent
    return packages


# First-party packages only. This map drives the per-package parametrization, so it
# deliberately excludes submodules.
PACKAGES = _discover_packages(submodules=False)

# Packages vendored under src/external_dependencies. A config may legitimately
# reference one — a gripper description from ros2_kortex, for instance — and those
# references are checkable because the package is in this tree. Keeping them out of
# PACKAGES but resolvable here stops them falling through the "supplied by the base
# image" escape hatch unchecked.
SUBMODULE_PACKAGES = _discover_packages(submodules=True)
CONFIG_PACKAGES = sorted(
    name
    for name, path in PACKAGES.items()
    if (path / "config" / "config.yaml").is_file()
)


def _inheritance_chain(package: str) -> list[dict]:
    """Return configs from `package` up to the root, most-derived first."""
    chain = []
    seen = set()
    current = package
    while current:
        assert current not in seen, f"based_on_package cycle through {current}"
        seen.add(current)
        assert current in PACKAGES, f"{current} names a package not in this workspace"
        config = yaml.safe_load(
            (PACKAGES[current] / "config" / "config.yaml").read_text(encoding="utf-8")
        )
        chain.append(config)
        current = config.get("based_on_package")
    return chain


def _resolve(package: str) -> dict:
    """Merge a config's inheritance chain root-first, child values winning."""
    resolved: dict = {}
    for config in reversed(_inheritance_chain(package)):
        resolved = merge(resolved, config)
    return resolved


def _file_locations(node, trail: str = ""):
    """Yield (trail, package, path) for every node holding a package/path pair."""
    if isinstance(node, dict):
        if "package" in node and "path" in node:
            yield trail, node["package"], node["path"]
        if "package_name" in node and "relative_path" in node:
            yield trail, node["package_name"], node["relative_path"]
        for key, value in node.items():
            yield from _file_locations(value, f"{trail}.{key}" if trail else key)
    elif isinstance(node, list):
        for index, value in enumerate(node):
            yield from _file_locations(value, f"{trail}[{index}]")


def test_workspace_has_config_packages() -> None:
    """Guard against the discovery helpers silently finding nothing to test."""
    assert CONFIG_PACKAGES, f"no config packages discovered under {SRC_DIR}"


@pytest.mark.parametrize("config_package", CONFIG_PACKAGES)
def test_referenced_files_exist(config_package: str) -> None:
    """Every {package, path} pair in the resolved config points at a real file."""
    misses = []
    for trail, package, relative_path in _file_locations(_resolve(config_package)):
        package_dir = PACKAGES.get(package) or SUBMODULE_PACKAGES.get(package)
        if package_dir is None:
            # Genuinely not in this tree: supplied by the MoveIt Pro base image. This
            # skip is only correct for those — a submodule package resolves above.
            continue
        if not (package_dir / relative_path).exists():
            misses.append(f"{trail} -> {package}/{relative_path}")
    assert not misses, f"{config_package} references missing files: " + ", ".join(
        misses
    )


@pytest.mark.parametrize("config_package", CONFIG_PACKAGES)
def test_no_duplicate_urdf_params(config_package: str) -> None:
    """No urdf_params key survives resolution twice.

    `merge` matches an inherited list entry with `if item.get(key)`, a truthiness
    test rather than a key-presence test. A parent entry whose value is falsy —
    an empty string, 0, False — therefore never matches, so a child's override is
    appended alongside it instead of replacing it. Which value reaches the xacro
    then depends only on list order, via process_mappings_dict's dict update.
    """
    params = (
        _resolve(config_package)
        .get("hardware", {})
        .get("robot_description", {})
        .get("urdf_params", [])
    )
    keys = [key for entry in params for key in entry]
    duplicated = sorted({key for key in keys if keys.count(key) > 1})
    assert not duplicated, (
        f"{config_package} resolves these urdf_params more than once, so which "
        f"value reaches the xacro depends on list order: {duplicated}. A falsy "
        "value in a parent config is the usual cause."
    )


@pytest.mark.parametrize("config_package", CONFIG_PACKAGES)
def test_declared_controllers_are_used(config_package: str) -> None:
    """Every controller declared in the manifest appears in a controller list.

    The lists are the two startup lists and controllers_not_managed, which MoveIt
    Pro 10.3 and later check the same way, warning at startup about the rest.

    The inverse of test_startup_controllers_are_configured. A controller declared
    under controller_manager but named in neither startup list is never loaded, so
    its parameters are never validated — which is how a twist_controller survived
    in this manifest with a `joint: tcp` that only the Kortex hardware interface
    exports, and that therefore could never load under the mock hardware this
    shared manifest is also used by.
    """
    resolved = _resolve(config_package)
    ros2_control = resolved.get("ros2_control", {})
    manifest_location = ros2_control.get("config", {})
    manifest_path = PACKAGES[manifest_location["package"]] / manifest_location["path"]
    declared = (
        yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
        .get("controller_manager", {})
        .get("ros__parameters", {})
    )

    named = set(ros2_control.get("controllers_active_at_startup") or []) | set(
        ros2_control.get("controllers_inactive_at_startup") or []
    )
    # As in MoveIt Pro 10.3's startup check, controllers_not_managed names a
    # declared controller that MoveIt Pro should not spawn.
    not_managed = set(ros2_control.get("controllers_not_managed") or [])
    assert not named & not_managed, (
        f"{config_package} both starts and does not manage {sorted(named & not_managed)}; "
        "a config that starts an inherited not-managed controller must also replace "
        "controllers_not_managed"
    )
    controller_names = {
        name
        for name, entry in declared.items()
        if isinstance(entry, dict) and "type" in entry
    }
    unused = controller_names - named - not_managed
    assert not unused, (
        f"{config_package} declares controllers that no controller list names, so they "
        f"never load and their parameters are never validated: {sorted(unused)}"
    )


def test_hardware_config_activates_the_fault_controller() -> None:
    """kinova_gen3_hw activates fault_controller, or it boots permanently faulted.

    protective_stop_manager_node, started by the hardware config's
    additional_driver_launch_file, watchdogs /fault_controller/internal_fault and reports a
    NONRECOVERABLE_FAULT once it has seen a message and then goes stale. On mock
    that topic comes from mock_kinova_client_node; on hardware only the real
    fault_controller publishes it. This is the invariant the hardware config hinges
    on, and test_declared_controllers_are_used deliberately exempts
    fault_controller, so without this nothing would catch its removal.
    """
    active = (
        _resolve("kinova_gen3_hw")
        .get("ros2_control", {})
        .get("controllers_active_at_startup", [])
    )
    assert "fault_controller" in active, (
        "kinova_gen3_hw must activate fault_controller; resolved "
        f"controllers_active_at_startup is {active}"
    )


@pytest.mark.parametrize("config_package", CONFIG_PACKAGES)
def test_runtime_launch_file_is_declared_and_non_empty(config_package: str) -> None:
    """Every config declares runtime_launch_file, and the file it names has content.

    MoveIt Pro 10.0 replaced the by-name `agent_bridge.launch.xml` lookup with a
    required `runtime_launch_file` config key, so the Runtime launches whatever the
    config points at. test_referenced_files_exist proves that path resolves, but a
    0-byte file resolves too — that is exactly the failure a 0-byte bringup.launch.py
    produced in this workspace — so check the key is present and the file has content.
    """
    entry = _resolve(config_package).get("runtime_launch_file")
    assert entry, f"{config_package} does not declare runtime_launch_file"
    assert "package" in entry and "path" in entry, (
        f"{config_package}: runtime_launch_file must set both package and path; "
        f"it is replaced atomically on inheritance, not merged. Got {entry}"
    )
    launch_file = PACKAGES[entry["package"]] / entry["path"]
    assert launch_file.is_file(), f"{config_package} is missing {launch_file}"
    assert launch_file.stat().st_size > 0, f"{config_package}: {launch_file} is empty"


# Attribute names BT.CPP and the Objective editor reserve for their own use. The
# REST API rejects a Subtree that declares one as a port, so the editor cannot open
# the Objective at all.
RESERVED_PORT_NAMES = frozenset(
    {"name", "ID", "_autoremap", "_uuid", "_collapsed", "_external", "_skipIf"}
)


def _objective_files() -> list[Path]:
    """Every Objective XML shipped by a first-party package in this workspace."""
    return sorted(
        f for pkg in PACKAGES.values() for f in (pkg / "objectives").glob("*.xml")
    )


def test_objective_ports_declare_no_reserved_names() -> None:
    """No Subtree declares a reserved attribute as a port.

    `<input_port name="_collapsed"/>` and friends make the Runtime's REST API
    return HTTP 500 for that Objective, so the editor cannot open it. The tree
    still loads and runs, so nothing surfaces until someone clicks Edit.
    """
    offenders = []
    for path in _objective_files():
        for element in ET.parse(path).iter():
            if element.tag in ("input_port", "output_port", "inout_port"):
                if element.get("name") in RESERVED_PORT_NAMES:
                    offenders.append(
                        f"{path.name}: <{element.tag} name=\"{element.get('name')}\">"
                    )
    assert (
        not offenders
    ), "Objectives declare reserved attribute names as ports: " + "; ".join(offenders)


def test_objectives_load_in_the_objective_editor() -> None:
    """Every Objective parses with the converter the Runtime's REST API uses.

    Catches the whole class of "the tree runs but the editor returns HTTP 500",
    which no Behavior-registry or config check sees. Skipped where the REST API
    package is unavailable, so this stays runnable outside the product image.
    The XML is parsed with lxml, as the REST API parses it: the converter calls
    lxml-only methods such as `xpath()`.
    """
    converter = pytest.importorskip(
        "moveit_studio_rest_api.converters.behavior_tree_converter",
        reason="moveit_studio_rest_api is only present inside the MoveIt Pro image",
    )
    lxml_etree = pytest.importorskip(
        "lxml.etree", reason="lxml ships with moveit_studio_rest_api"
    )
    failures = []
    for path in _objective_files():
        try:
            root = lxml_etree.parse(str(path)).getroot()
            converter.BehaviorTreeConverter().from_xml(root)
        except Exception as exc:  # noqa: BLE001 - report every offender, not the first
            failures.append(f"{path.name}: {type(exc).__name__}: {exc}")
    assert not failures, "Objectives the editor cannot open:\n  " + "\n  ".join(
        failures
    )


def _declared_ports(path: Path) -> dict[str, set[str]]:
    """Ports each Behavior Tree in `path` declares, keyed by tree ID."""
    root = ET.parse(path).getroot()
    tree_ids = {tree.get("ID") for tree in root.iter("BehaviorTree")}
    ports: dict[str, set[str]] = {tree_id: set() for tree_id in tree_ids}
    for model in root.iter("SubTree"):
        if model.get("ID") in tree_ids:
            ports[model.get("ID")] |= {
                port.get("name")
                for port in model
                if port.tag in ("input_port", "output_port", "inout_port")
            }
    return ports


def test_core_objective_overrides_accept_every_core_port() -> None:
    """A workspace Objective that reuses a core Objective's ID accepts all its ports.

    The workspace copy replaces the core one everywhere, including inside core
    Objectives that call it as a Subtree, and a port the copy does not declare is
    silently dropped. A stale `Move to Joint State` dropped `execution_pipeline`,
    so every core `... (JTC)` Objective failed, and `require_user_approval`, so
    motion ran without the approval prompt its caller asked for. Skipped where
    the core Objectives are not installed.
    """
    ament_index = pytest.importorskip(
        "ament_index_python.packages",
        reason="ament_index_python is only present in a ROS environment",
    )
    try:
        core_dir = (
            Path(ament_index.get_package_share_directory("moveit_pro_objectives"))
            / "objectives"
        )
    except ament_index.PackageNotFoundError:
        pytest.skip("moveit_pro_objectives is only present inside the MoveIt Pro image")
    core_ports: dict[str, set[str]] = {}
    for path in core_dir.rglob("*.xml"):
        core_ports.update(_declared_ports(path))
    assert core_ports, f"no core Objectives found under {core_dir}"

    offenders = []
    for path in _objective_files():
        for tree_id, ports in _declared_ports(path).items():
            missing = core_ports.get(tree_id, set()) - ports
            if missing:
                offenders.append(
                    f"{path.parent.parent.name}/{path.name} '{tree_id}' "
                    f"drops {sorted(missing)}"
                )
    assert not offenders, (
        "Objectives override a core Objective but drop ports its callers pass:\n  "
        + "\n  ".join(offenders)
    )


@pytest.mark.parametrize("config_package", CONFIG_PACKAGES)
def test_srdf_declares_an_end_effector(config_package: str) -> None:
    """Every config's SRDF declares an end effector, or IMarker teleop draws nothing.

    The Teleoperation IMarker mode binds its gizmo to an end effector declared in
    the SRDF. With none declared the mode still appears in the UI and its "Reset
    Interactive Marker" button still responds, but no marker is drawn and nothing
    is ever dragged -- so no Objective is triggered and the failure leaves no trace
    in the logs. That silence is why this needs a test rather than a runtime check.
    """
    srdf_entry = _resolve(config_package)["hardware"]["robot_description"]["srdf"]
    srdf = (PACKAGES[srdf_entry["package"]] / srdf_entry["path"]).read_text()
    # Strip comments first: the SRDF explains this tag in prose above it, and an
    # unstripped scan matches the prose and reports a malformed declaration.
    srdf = re.sub(r"<!--.*?-->", "", srdf, flags=re.DOTALL)
    end_effectors = re.findall(r"<end_effector\b[^>]*>", srdf)
    assert end_effectors, (
        f"{config_package}: {srdf_entry['path']} declares no <end_effector>, so the "
        "Teleoperation IMarker mode will render no marker"
    )
    for tag in end_effectors:
        for attr in ("parent_link", "group"):
            assert (
                f"{attr}=" in tag
            ), f"{config_package}: <end_effector> missing {attr}: {tag}"
        group = re.search(r'group="([^"]+)"', tag).group(1)
        assert f'<group name="{group}"' in srdf, (
            f"{config_package}: <end_effector> names group {group!r}, "
            "which the SRDF does not define"
        )


@pytest.mark.parametrize("config_package", CONFIG_PACKAGES)
def test_no_unreachable_content_directories(config_package: str) -> None:
    """Objectives and waypoints a config ships are actually loaded by that config.

    A package can ship an objectives/ or waypoints/ directory that its resolved
    config never points into — because the parent's entry was inherited rather
    than overridden. Nothing errors; the content is just silently ignored, which
    is worse than a missing file because the config appears to work while
    running the parent's Objectives and waypoints instead.
    """
    package_dir = PACKAGES[config_package]
    referenced = {
        (PACKAGES[package] / relative_path).resolve()
        for _, package, relative_path in _file_locations(_resolve(config_package))
        if package in PACKAGES
    }

    unreachable = set()
    for directory in ("objectives", "waypoints"):
        candidate = package_dir / directory
        if not candidate.is_dir():
            continue
        # Reachable if the directory itself, or anything inside it, is referenced.
        if not any(
            path == candidate.resolve() or candidate.resolve() in path.parents
            for path in referenced
        ):
            unreachable.add(directory)

    expected = KNOWN_UNREACHABLE_CONTENT.get(config_package, frozenset())
    assert unreachable == expected, (
        f"{config_package} unreachable content directories changed: "
        f"expected {sorted(expected) or 'none'}, found {sorted(unreachable) or 'none'}. "
        "Either point the config at them, delete them, or update "
        "KNOWN_UNREACHABLE_CONTENT if this is a deliberate gap."
    )


@pytest.mark.parametrize("config_package", CONFIG_PACKAGES)
def test_startup_controllers_are_configured(config_package: str) -> None:
    """Controllers listed at startup have a type and a parameter block."""
    resolved = _resolve(config_package)
    ros2_control = resolved.get("ros2_control", {})
    manifest_location = ros2_control.get("config", {})
    manifest_package = manifest_location.get("package")
    assert manifest_package in PACKAGES, (
        f"{config_package} resolves ros2_control.config to "
        f"{manifest_package!r}, which is not a package in this workspace"
    )

    manifest_path = PACKAGES[manifest_package] / manifest_location["path"]
    assert (
        manifest_path.is_file()
    ), f"{config_package}: missing manifest {manifest_path}"
    manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
    declared = manifest.get("controller_manager", {}).get("ros__parameters", {})

    named = list(ros2_control.get("controllers_active_at_startup") or []) + list(
        ros2_control.get("controllers_inactive_at_startup") or []
    )
    assert named, f"{config_package} names no startup controllers"

    problems = []
    for controller in named:
        entry = declared.get(controller)
        if not isinstance(entry, dict) or "type" not in entry:
            problems.append(f"{controller}: no type declared in controller_manager")
        elif (
            controller not in manifest
            and controller not in CONTROLLERS_WITHOUT_PARAMETER_BLOCK
        ):
            problems.append(f"{controller}: no top-level parameter block")
    assert not problems, f"{config_package} controller issues: " + ", ".join(problems)
