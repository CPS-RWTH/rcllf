# Copyright 2026 rcllf Contributors
# Licensed under the Apache License, Version 2.0

"""lfc package emission of ``colcon lf-generate``.

Concern: writing one generated lfc package of a single (non-federated)
system: the LF artifacts, the correspondence and trace manifests and the
package files. Split out of ``colcon_lf.verb.generate``, which
re-exports every name.
"""

from __future__ import annotations

from pathlib import Path

from colcon_lf.generation.factory_emitter import (
    emit_empty_node_factories_cpp,
    emit_headerless_factory_suffix,
    emit_node_factories_cpp,
)
from colcon_lf.verb.generate_staging import (
    _HEADERLESS_FACTORY_INCLUDES,
    _stage_node_source_or_fail,
    _staged_define_lines,
    _staged_node_dest,
    _factory_entries,
    _stage_component_instances,
    _STAGED_MAIN_PRAGMA,
)
from colcon_lf.verb.generate_config import (
    _timer_offsets_launch,
    _copy_timer_offsets_helper,
    _declare_external_topics,
)


# ---------------------------------------------------------------------------
# lfc artifact helpers
# ---------------------------------------------------------------------------

def _write_correspondence_json(pkg_dir: Path, corr_edges) -> None:
    """Write the topic edge table next to the package's package.xml."""
    import json

    pkg_dir.mkdir(parents=True, exist_ok=True)
    rows = [e.to_json() for e in corr_edges]
    (pkg_dir / "correspondence.json").write_text(
        json.dumps(rows, indent=2) + "\n", encoding="utf-8",
    )


def _emit_lfc_artifacts(
    *,
    auto_transition: dict | None = None,
    system_json: Path,
    out_dir: Path,
    lf_system,
    graph,
    foreign_executor_acks: list[tuple[str, str]] | None = None,
    tf2_configs: list[tuple[str, int, str]] | None = None,
    external_topics: set[str] | None = None,
    external_anchors: dict | None = None,
    timer_period_overrides: dict[str, dict[str, float]] | None = None,
    launch_lf_args: list[str] | None = None,
) -> str:
    """Emit the reaction-ID header, init cpp, and lfc-specific package skeleton.

    Returns the ``lf_generated_<package>_<name>`` package name actually used,
    so callers record the same name lf-build/ros2-lf discover later.
    ``timer_period_overrides`` is the one *lf_system* was generated with.
    """
    from colcon_lf.generation.binding_header_emitter import (
        collect_publisher_qos,
        collect_rid_table,
        emit_reaction_ids_header,
        emit_rid_init_cpp,
    )
    from colcon_lf.generation.binding_key import build_binding_keys
    from colcon_lf.generation.node_identity import build_node_identities

    # Per-instance component list into system.json — the runtime reads it there
    # and loads one component per entry, keyed by binding_key.
    _stage_component_instances(
        system_json=system_json,
        graph=graph,
        binding_keys=build_binding_keys(graph.nodes),
        identities=build_node_identities(graph),
    )

    # Build class_to_reactor map from the already-generated lf_system
    class_to_reactor = {r.name: r for r in lf_system.reactors}

    rid_table = collect_rid_table(
        class_to_reactor, graph, timer_period_overrides=timer_period_overrides,
    )
    header_text = emit_reaction_ids_header(rid_table)

    include_dir = out_dir / "include"
    include_dir.mkdir(parents=True, exist_ok=True)
    header_file = include_dir / "ros2_lf_reaction_ids.h"
    header_file.write_text(header_text, encoding="utf-8")
    print(f"  -> {header_file}")

    # Generated colcon package skeleton: lf_generated_<package>_{stem}/
    # Emit to packages/lf-generated/ (sibling of lf-analysis/) rather than
    # inside lf-analysis/ so it never touches the user's src/ directory.
    # Package-qualified: source_package comes from the standard
    # lf-analysis/<package>/<stem>/system.json layout (see _output_path in
    # verb/analyze.py) — system_json.parent is the stem dir, .parent.parent
    # the package dir.
    from colcon_lf.generation.lf_naming import (
        generated_lfc_package_name, generated_package_stem,
    )

    stem = generated_package_stem(lf_system.name)
    source_package = system_json.parent.parent.name
    pkg_name = generated_lfc_package_name(source_package, stem)
    lf_analysis_root = system_json.parent.parent.parent  # e.g. packages/lf-analysis/
    lf_generated_root = lf_analysis_root.parent / "lf-generated"
    lf_generated_root.mkdir(parents=True, exist_ok=True)
    pkg_dir = lf_generated_root / pkg_name

    # Emit ros2_lf_reaction_ids_init.cpp into the package src/ dir
    src_dir = pkg_dir / "src"
    src_dir.mkdir(parents=True, exist_ok=True)
    init_cpp_text = emit_rid_init_cpp(
        rid_table, pkg_name, corr_edges=getattr(lf_system, "corr_edges", None),
        foreign_executor_acks=foreign_executor_acks,
        tf2_configs=tf2_configs,
        publisher_qos=collect_publisher_qos(graph),
        lf_system=lf_system,
    )
    init_cpp_file = src_dir / "ros2_lf_reaction_ids_init.cpp"
    init_cpp_file.write_text(init_cpp_text, encoding="utf-8")
    print(f"  -> {init_cpp_file}")
    _write_correspondence_json(pkg_dir, getattr(lf_system, "corr_edges", None) or [])

    # Bundle the .lf file and RID header inside the package so it's self-contained.
    import shutil
    lf_file_src = out_dir / f"{lf_system.name}.lf"
    pkg_lf_dir = pkg_dir / "lf"
    pkg_lf_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(lf_file_src, pkg_lf_dir / lf_file_src.name)
    pkg_lf_include_dir = pkg_lf_dir / "include"
    pkg_lf_include_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(header_file, pkg_lf_include_dir / "ros2_lf_reaction_ids.h")
    # Install system.json and exec_config.json with the package, so the
    # launch file finds them through the share directory from any cwd. A
    # relative lf-analysis/ path read from the wrong cwd once loaded 0
    # components. The copies match the RID table built above.
    shutil.copy2(system_json, pkg_dir / "system.json")
    staged_exec_config = system_json.parent / "exec_config.json"
    if staged_exec_config.is_file():
        shutil.copy2(staged_exec_config, pkg_dir / "exec_config.json")

    _emit_lfc_package(
        auto_transition=auto_transition,
        pkg_dir=pkg_dir,
        pkg_name=pkg_name,
        lf_system=lf_system,
        graph=graph,
        lf_file=out_dir / f"{lf_system.name}.lf",
        system_json=system_json,
        external_topics=external_topics,
        external_anchors=external_anchors,
        launch_lf_args=launch_lf_args,
    )
    _emit_trace_manifest(
        system_json=system_json, pkg_dir=pkg_dir, lf_system=lf_system, rid_table=rid_table,
    )
    print(f"  -> {pkg_dir}/ (lfc package)")
    return pkg_name


def _emit_trace_manifest(*, system_json: Path, pkg_dir: Path, lf_system, rid_table) -> str:
    """Static trace manifest next to resolved_model.json, and the
    executable's ``rcllf_trace_build_info`` source. Returns the manifest hash."""
    from colcon_lf.generation.trace_manifest import (
        BUILD_INFO_CPP,
        STATIC_MANIFEST_NAME,
        build_static_manifest,
        emit_build_info_cpp,
        find_provider_marker,
        generated_source_hash,
        write_static_manifest,
    )

    model_hash = None
    resolved_model_path = system_json.parent / "resolved_model.json"
    if resolved_model_path.is_file():
        from colcon_lf.resolved_model.model import from_json

        model_hash = from_json(resolved_model_path.read_text(encoding="utf-8")).model_hash
    source_hash = generated_source_hash(pkg_dir)
    doc = build_static_manifest(
        executables=[lf_system.name],
        corr_edges=getattr(lf_system, "corr_edges", None) or [],
        rid_table=rid_table,
        model_hash=model_hash,
        generated_source_hash=source_hash,
        provider_marker=find_provider_marker(),
    )
    manifest_path = system_json.parent / STATIC_MANIFEST_NAME
    manifest_hash = write_static_manifest(doc, manifest_path)
    (pkg_dir / "src" / BUILD_INFO_CPP).write_text(
        emit_build_info_cpp(manifest_hash, source_hash, model_hash), encoding="utf-8",
    )
    print(f"  -> {manifest_path} (sha256 {manifest_hash[:12]})")
    return manifest_hash


def _emit_lfc_package(
    *,
    auto_transition: dict | None = None,
    pkg_dir: Path,
    pkg_name: str,
    lf_system,
    graph,
    lf_file: Path,
    system_json: Path | None = None,
    external_topics: set[str] | None = None,
    external_anchors: dict | None = None,
    launch_lf_args: list[str] | None = None,
) -> None:
    """Write the generated colcon package skeleton for lfc compilation.
    ``launch_lf_args`` are reactor-c arguments the launch file bakes in
    (``-f true`` for ``--fast``)."""
    import textwrap

    from colcon_lf.generation.lf_naming import generated_package_stem

    stem = lf_system.name

    import shutil as _shutil

    from colcon_lf.generation.binding_key import build_binding_keys
    from colcon_lf.generation.node_identity import build_node_identities

    binding_keys = build_binding_keys(graph.nodes)
    identities = build_node_identities(graph)

    component_nodes = [ni for ni in graph.nodes.values() if ni.takes_component_path]
    # (node_key, NodeInfo) so the binding key / launch identity join stays exact.
    non_component_items = [
        (key, ni) for key, ni in graph.nodes.items() if not ni.takes_component_path
    ]
    non_component_nodes = [ni for _, ni in non_component_items]

    component_packages: list[str] = sorted({ni.package for ni in component_nodes if ni.package})
    non_component_packages: list[str] = sorted({ni.package for ni in non_component_nodes if ni.package})
    extra_packages: set[str] = set()
    all_nodes = list(graph.nodes.values())
    if any(getattr(ni, "action_servers", []) or getattr(ni, "action_clients", []) for ni in all_nodes):
        extra_packages.add("rclcpp_action")
    direct_packages = set(component_packages) | set(non_component_packages) | extra_packages
    # Add transitive deps from each non-component node's package.xml so headers
    # like std_msgs/msg/string.hpp are available at compile time.
    transitive: set[str] = set()
    if system_json is not None and non_component_packages:
        from colcon_lf.generation.package_deps import _read_package_deps
        workspace_src = system_json.parent
        for _ in range(6):
            workspace_src = workspace_src.parent
            if (workspace_src / "src").is_dir():
                break
        for pkg in non_component_packages:
            for dep in _read_package_deps(workspace_src / "src", pkg):
                if dep not in direct_packages:
                    transitive.add(dep)
    all_dep_packages: list[str] = sorted(direct_packages | transitive)

    # Directories
    src_dir = pkg_dir / "src"
    launch_dir = pkg_dir / "launch"
    src_dir.mkdir(parents=True, exist_ok=True)
    launch_dir.mkdir(parents=True, exist_ok=True)

    # Stage non-component source files as pkg_dir/src/nodes/<pkg>/<basename>
    # Prepend "#define main lf_unused_main_N" directly into the staged copy so
    # the node's main() doesn't collide with lfc's generated main().
    staged_sources: list[tuple[str, str, str, int]] = []  # (class_name, pkg, rel_path, idx)

    if non_component_nodes:
        nodes_dir = src_dir / "nodes"
        nodes_dir.mkdir(parents=True, exist_ok=True)

        # Iterate the (node_key, NodeInfo) pairs, not the bare NodeInfos: the
        # key is what the per-node auto_transition map is keyed by.
        # Enumeration order is identical — non_component_nodes is built from
        # non_component_items — so staging indices are unchanged.
        staged_text: dict = {}
        staged_from: dict = {}
        for idx, (node_key, ni) in enumerate(non_component_items):
            src_file = str(ni.source_file) if ni.source_file else ""
            pkg_nodes_dir = nodes_dir / (ni.package or "unknown")
            pkg_nodes_dir.mkdir(exist_ok=True)
            dest = _staged_node_dest(pkg_nodes_dir, src_file, ni, staged_from)
            define_line = (
                _staged_define_lines(ni)
                + f"#define main lf_unused_main_{idx}\n"
                + _STAGED_MAIN_PRAGMA
            )
            # Header-less nodes (class defined directly in the .cpp, e.g. the
            # autoware_reference_launch wrappers) cannot be instantiated from
            # node_factories.cpp — there is no header to include and the class
            # may live in the global namespace. Append a factory function to
            # the staged copy, where the class definition is visible;
            # node_factories.cpp calls it through an extern declaration.
            factory_suffix = ""
            if not ni.header_file:
                define_line += _HEADERLESS_FACTORY_INCLUDES
                factory_suffix = emit_headerless_factory_suffix(
                    idx, ni.class_name,
                    qualified_name=getattr(ni, "qualified_name", "") or "",
                    auto_transition=(auto_transition or {}).get(node_key, True),
                )
            # Two instances of one class share one source file: stage it once
            # and append each instance's factory (see the federated loop).
            if dest in staged_text:
                staged_text[dest] += factory_suffix
                dest.write_text(staged_text[dest], encoding="utf-8")
                continue
            original = _stage_node_source_or_fail(src_file, ni)
            staged_text[dest] = define_line + original + factory_suffix
            dest.write_text(staged_text[dest], encoding="utf-8")
            rel_path = f"src/nodes/{ni.package or 'unknown'}/{dest.name}"
            staged_sources.append((ni.class_name, ni.package or "", rel_path, idx))

    # --- src/node_factories.cpp ---
    # Uses a named function (not __attribute__((constructor))) because nodes
    # require rclcpp::init() before construction. ros2_lf_startup.cpp calls
    # ros2_lf_register_all_nodes() after rclcpp::init() inside its constructor.
    # Registration is keyed by binding key (one entry per node *instance*), and
    # each instance is constructed with launch-model name/namespace remaps.
    if non_component_nodes:
        entries = _factory_entries(
            non_component_items, binding_keys, identities, auto_transition,
        )
        (src_dir / "node_factories.cpp").write_text(emit_node_factories_cpp(entries))
    else:
        # Emit an empty stub so CMakeLists.txt can always reference it
        (src_dir / "node_factories.cpp").write_text(emit_empty_node_factories_cpp())

    # --- CMakeLists.txt ---
    dep_find = "\n".join(
        f"find_package({p} REQUIRED)" for p in all_dep_packages
    )
    dep_ament = " ".join(all_dep_packages) if all_dep_packages else ""
    dep_include_dirs = "\n            ".join(
        f"${{{p}_INCLUDE_DIRS}}" for p in all_dep_packages
    )
    dep_libraries = "\n            ".join(
        f"${{{p}_LIBRARIES}}" for p in all_dep_packages
    )

    # Build CMake snippet for non-component node sources.
    # The #define main lf_unused_main_N is already prepended into each staged
    # source file, so no set_source_files_properties trick is needed here.
    nc_cmake_snippet = ""
    if staged_sources:
        src_lines = "\n".join(
            f"    ${{CMAKE_CURRENT_SOURCE_DIR}}/{rel_path}"
            for _, _, rel_path, _ in staged_sources
        )
        nc_cmake_snippet = (
            f"\n# Non-component node sources (#define main already prepended in staged copy)\n"
            f"target_sources({stem} PRIVATE\n{src_lines}\n)\n"
        )
    from colcon_lf.generation.lfc_runtime import cmake_runtime_check, patch_checker
    # The emitted CMake re-checks the lfc runtime at configure time.
    lfc_runtime_check = textwrap.indent(
        cmake_runtime_check(patch_checker(pkg_dir)), " " * 8).lstrip()
    cmake_text = textwrap.dedent(f"""\
        cmake_minimum_required(VERSION 3.19)
        project({pkg_name})

        find_package(ament_cmake REQUIRED)
        find_package(rclcpp REQUIRED)
        find_package(rclcpp_components REQUIRED)
        find_package(ros2_lf_binding REQUIRED)
        {dep_find}

        # ---------------------------------------------------------------------------
        # Step 1: Run lfc to generate reactor-c sources (code-gen only, no compile)
        # ---------------------------------------------------------------------------
        set(LFC_BIN "$ENV{{LFC}}")
        if("${{LFC_BIN}}" STREQUAL "")  # a string test: LFC=OFF names a program
            set(LFC_BIN "/opt/lfc/bin/lfc")
        endif()
        {lfc_runtime_check}

        # Copy the .lf file into the build dir before invoking lfc.
        # lfc resolves its output path relative to the source file location,
        # so if the source is outside the build tree the generated path contains
        # ".." components that lfc cannot write through.  Staging the file here
        # keeps all paths inside CMAKE_CURRENT_BINARY_DIR.
        set(LF_GEN_DIR "${{CMAKE_CURRENT_BINARY_DIR}}/lf-src")
        set(LF_SRC_STAGED "${{LF_GEN_DIR}}/{stem}.lf")
        execute_process(
            COMMAND ${{CMAKE_COMMAND}} -E make_directory ${{LF_GEN_DIR}}
        )
        execute_process(
            COMMAND ${{CMAKE_COMMAND}} -E copy
                "${{CMAKE_CURRENT_SOURCE_DIR}}/lf/{stem}.lf"
                "${{LF_SRC_STAGED}}"
        )
        # LFC_BIN is the file the runtime check judged, quoted: an unquoted
        # expansion splits a path at a semicolon and runs another program.
        execute_process(
            COMMAND "${{LFC_BIN}}" --no-compile -o ${{LF_GEN_DIR}} ${{LF_SRC_STAGED}}
            RESULT_VARIABLE LFC_RESULT
        )
        if(NOT LFC_RESULT EQUAL 0)
            message(FATAL_ERROR "lfc failed with exit code ${{LFC_RESULT}}")
        endif()

        # Locate lfc's generated CMakeLists.txt — the path under src-gen/ depends
        # on how lfc resolves the .lf file location, so we glob for it.
        file(GLOB_RECURSE LF_GEN_CMAKES
            "${{LF_GEN_DIR}}/src-gen/*/CMakeLists.txt"
        )
        # Filter to the top-level one for {stem} (not lib/ or platform/ subdirs)
        set(LF_GEN_SRCS_DIR "")
        foreach(_cmake_file IN LISTS LF_GEN_CMAKES)
            get_filename_component(_dir "${{_cmake_file}}" DIRECTORY)
            get_filename_component(_name "${{_dir}}" NAME)
            if(_name STREQUAL "{stem}")
                set(LF_GEN_SRCS_DIR "${{_dir}}")
                break()
            endif()
        endforeach()
        if(NOT LF_GEN_SRCS_DIR)
            message(FATAL_ERROR "Could not find lfc-generated CMakeLists.txt for {stem} under ${{LF_GEN_DIR}}/src-gen/")
        endif()
        message(STATUS "lfc generated sources at: ${{LF_GEN_SRCS_DIR}}")

        # ---------------------------------------------------------------------------
        # Step 2: Build using lfc's own generated CMakeLists.txt (handles includes)
        #         then add our binding sources to the lfc target.
        # ---------------------------------------------------------------------------
        add_subdirectory(${{LF_GEN_SRCS_DIR}} lf-build)

        # lfc names its target after the main reactor ('{stem}')
        set(LF_TARGET {stem})

        # Add our generated init/startup files to the lfc-created target.
        # No separate main.cpp — lfc already provides main() in {stem}.cpp.
        target_sources(${{LF_TARGET}} PRIVATE
            src/ros2_lf_startup.cpp
            src/ros2_lf_reaction_ids_init.cpp
            src/node_factories.cpp
            src/rcllf_trace_build_info.cpp
        )
        # The rcl-level publication gate must be in the executable
        # (installed by ros2_lf_binding under share/ros2_lf_binding/src).
        target_sources(${{LF_TARGET}} PRIVATE ${{ros2_lf_binding_DIR}}/../src/publication_gate.cpp)
        # So does the rclcpp clock gate (ROS-time sleeps,
        # jump handlers and clock reads rcllf cannot drive from LF time).
        target_sources(${{LF_TARGET}} PRIVATE ${{ros2_lf_binding_DIR}}/../src/clock_gate.cpp)
        # And the rcl_action gate (counted action channels).
        target_sources(${{LF_TARGET}} PRIVATE ${{ros2_lf_binding_DIR}}/../src/action_gate.cpp)
        {nc_cmake_snippet}
        target_include_directories(${{LF_TARGET}} PRIVATE
            ${{CMAKE_CURRENT_SOURCE_DIR}}/lf/include
        )

        # Use plain target_link_libraries (not ament_target_dependencies) because
        # lfc's generated CMakeLists.txt uses the old-style (plain) signature and
        # CMake forbids mixing keyword and plain style on the same target.
        target_include_directories(${{LF_TARGET}} SYSTEM PRIVATE
            ${{rclcpp_INCLUDE_DIRS}}
            ${{rclcpp_components_INCLUDE_DIRS}}
            ${{ros2_lf_binding_INCLUDE_DIRS}}
            {dep_include_dirs}
        )
        target_link_libraries(${{LF_TARGET}} PRIVATE
            ${{rclcpp_LIBRARIES}}
            ${{rclcpp_components_LIBRARIES}}
            ${{ros2_lf_binding_LIBRARIES}}
            {dep_libraries}
        )

        install(TARGETS ${{LF_TARGET}}
            DESTINATION lib/${{PROJECT_NAME}}
        )
        install(DIRECTORY launch/
            DESTINATION share/${{PROJECT_NAME}}/launch
        )
        if(EXISTS "${{CMAKE_CURRENT_SOURCE_DIR}}/system.json")
            install(FILES system.json
                DESTINATION share/${{PROJECT_NAME}}
            )
        endif()
        if(EXISTS "${{CMAKE_CURRENT_SOURCE_DIR}}/exec_config.json")
            install(FILES exec_config.json
                DESTINATION share/${{PROJECT_NAME}}
            )
        endif()

        ament_package()
    """)
    (pkg_dir / "CMakeLists.txt").write_text(cmake_text, encoding="utf-8")

    # --- package.xml ---
    _hardcoded_deps = {"rclcpp", "rclcpp_components", "ros2_lf_binding"}
    dep_xml_lines = "\n".join(
        f"  <depend>{p}</depend>"
        for p in all_dep_packages
        if p not in _hardcoded_deps
    )
    pkg_xml_text = (
        '<?xml version="1.0"?>\n'
        '<?xml-model href="http://download.ros.org/schema/package_format3.xsd"\n'
        '    schematypens="http://www.w3.org/2001/XMLSchema"?>\n'
        f'<package format="3">\n'
        f'  <name>{pkg_name}</name>\n'
        f'  <version>0.2.1</version>\n'
        f'  <description>Generated lfc package for {stem}</description>\n'
        f'  <maintainer email="harun.teper@cps.rwth-aachen.de">colcon-lf</maintainer>\n'
        f'  <license>Apache-2.0</license>\n'
        f'\n'
        f'  <buildtool_depend>ament_cmake</buildtool_depend>\n'
        f'\n'
        f'  <depend>rclcpp</depend>\n'
        f'  <depend>rclcpp_components</depend>\n'
        f'  <depend>ros2_lf_binding</depend>\n'
        f'{dep_xml_lines}\n'
        f'\n'
        f'  <export>\n'
        f'    <build_type>ament_cmake</build_type>\n'
        f'  </export>\n'
        f'</package>\n'
    )
    (pkg_dir / "package.xml").write_text(pkg_xml_text, encoding="utf-8")

    # --- src/ros2_lf_startup.cpp ---
    # lfc generates its own main() so we must NOT define another main().
    # We use __attribute__((constructor)) to run before main(), calling
    # rclcpp::init (via ros2_lf_runtime_init), loading all components via
    # ros2_lf_runtime_load_nodes (so they exist before startup reactions fire
    # and call ros2_lf_bind_node), then constructing non-component nodes.
    main_cpp_text = textwrap.dedent(f"""\
        // Auto-generated by colcon lf-generate. DO NOT EDIT.
        // Copyright 2024 rcllf Contributors
        // SPDX-License-Identifier: Apache-2.0
        #include <cstdlib>
        #include "ros2_lf_binding/ros2_lf_binding.h"

        void ros2_lf_reaction_ids_init();
        void ros2_lf_register_all_nodes();

        static void ros2_lf_shutdown_atexit() {{
            ros2_lf_runtime_shutdown();
        }}

        __attribute__((constructor))
        static void ros2_lf_pre_main_init() {{
            ros2_lf_reaction_ids_init();
            // argc/argv not available in constructor; pass 0/nullptr and let
            // ros2_lf_runtime_init read SYSTEM_JSON from the environment.
            static const char* argv0[] = {{"lf_bringup", nullptr}};
            int argc = 1;
            char** argv = const_cast<char**>(argv0);
            ros2_lf_runtime_init(argc, argv);
            // Register non-component nodes before ros2_lf_runtime_load_nodes()
            // queries the registry. Component nodes don't need pre-registration.
            ros2_lf_register_all_nodes();
            // Load nodes (components from class-loader + non-components from registry)
            // before the LF scheduler fires startup reactions that call ros2_lf_bind_node.
            ros2_lf_runtime_load_nodes();
            // Anchor LF logical time zero to the instant DDS discovery settles,
            // so the first tags are not released in a startup burst.
            ros2_lf_runtime_wait_ready();
            std::atexit(ros2_lf_shutdown_atexit);
        }}
    """)
    (src_dir / "ros2_lf_startup.cpp").write_text(
        _declare_external_topics(main_cpp_text, external_topics, external_anchors),
        encoding="utf-8",
    )

    # --- launch/lf_{stem}.launch.py ---
    # No 'name=' argument: lfc binaries do not accept --ros-args remapping,
    # which launch_ros injects when a node name is specified.
    # SYSTEM_JSON: prefer the env var (allows override), fall back to the
    # system.json installed in this package's share directory (federated path)
    # or the one found via ament_index at runtime.
    has_pkg_system_json = (pkg_dir / "system.json").is_file() or (
        system_json is not None and system_json.name == "system.json"
        and system_json.parent.name == pkg_name
    )
    if has_pkg_system_json:
        system_json_expr = (
            f'os.environ.get("SYSTEM_JSON", '
            f"os.path.join(get_package_share_directory('{pkg_name}'), 'system.json'))"
        )
        extra_import = "from ament_index_python.packages import get_package_share_directory\n"
    else:
        system_json_baked = str(system_json) if system_json is not None else ""
        system_json_expr = f'os.environ.get("SYSTEM_JSON", "{system_json_baked}")'
        extra_import = ""
    offsets_stmt, offsets_expr = _timer_offsets_launch(lf_system)
    launch_text = textwrap.dedent(f"""\
        # Auto-generated by colcon lf-generate. DO NOT EDIT.
        import os
        import runpy
        import shlex
        from launch import LaunchDescription
        from launch.actions import RegisterEventHandler
        from launch.event_handlers import OnProcessExit
        from launch_ros.actions import Node
        {extra_import}

        def _exit_fails_the_launch(event, context):
            # A program that exits nonzero (a failed
            # reconcile, a startup refusal, the stop bound) fails this launch,
            # so `ros2 launch` exits 1 and a run check cannot miss it. Without
            # it the launch exits 0 whatever its processes returned.
            if event.returncode != 0:
                raise RuntimeError(
                    f"rcllf: {stem} exited {{event.returncode}}, the run failed")


        def generate_launch_description():
            system_json = {system_json_expr}
            {offsets_stmt}
            # lf-generate stages the resolved execution policy next to
            # system.json; the runtime reads ROS2_LF_EXEC_CONFIG (absent file
            # -> built-in defaults). The stock launch passed it as a node
            # parameter; this is the lfc equivalent.
            exec_config = os.environ.get(
                "ROS2_LF_EXEC_CONFIG",
                os.path.join(os.path.dirname(system_json), "exec_config.json"),
            )
            program = Node(
                    package="{pkg_name}",
                    executable="{stem}",
                    output="screen",
                    # Reactor-c arguments. The generated default
                    # (["-f", "true"] for --fast), the run-time timer offsets
                    #, then RCLLF_LF_ARGS at launch time, e.g.
                    # "-f true -o 20 sec" (fast mode, timeout); reactor-c
                    # takes the last -f, so the env var wins.
                    arguments={list(launch_lf_args or [])!r}
                    + {offsets_expr}
                    + shlex.split(os.environ.get("RCLLF_LF_ARGS", "")),
                    # As for federates: SIGTERM when ros2
                    # launch dies, which it does on a SIGTERM without
                    # stopping its processes. The pid is this launch
                    # process's, evaluated here, not in the child.
                    additional_env={{
                        "SYSTEM_JSON": system_json,
                        "ROS2_LF_EXEC_CONFIG": exec_config,
                        "RCLLF_EXIT_WITH_PARENT": str(os.getpid()),
                    }},
            )
            return LaunchDescription([
                program,
                RegisterEventHandler(OnProcessExit(
                    target_action=program, on_exit=_exit_fails_the_launch)),
            ])
    """)
    (launch_dir / f"lf_{generated_package_stem(stem)}.launch.py").write_text(
        launch_text, encoding="utf-8"
    )
    _copy_timer_offsets_helper(launch_dir)
