import argparse
import os
import re
import shutil
import subprocess
from pathlib import Path


def find_class_name(header_path):
    text = Path(header_path).read_text(
        encoding="utf-8",
        errors="ignore",
    )

    match = re.search(
        r"class\s+(\w+)\s*:\s*public\s+Task",
        text,
    )

    if not match:
        raise RuntimeError(
            f"Could not find task class in {header_path}"
        )

    return match.group(1)


def normalize_task_dir(task_dir, argument_name):
    path = Path(task_dir)
    if path.is_absolute() or ".." in path.parts:
        raise ValueError(
            f"{argument_name} must be a relative path under mjpc/tasks"
        )

    normalized = path.as_posix().strip("/")
    if not normalized or normalized == ".":
        raise ValueError(f"{argument_name} must name a task directory")
    return normalized


def normalize_class_name(name):
    if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name):
        return name

    if "/" in name or "\\" in name:
        basename = Path(name).name
        words = re.findall(r"[A-Za-z0-9]+", basename)
        class_name = "".join(
            word[0].upper() + word[1:] for word in words
        )
        if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", class_name):
            return class_name

    raise ValueError(
        "--name must be a C++ class name or a task path whose final "
        "component can be converted to a class name"
    )


def strip_cpp_comments_and_literals(text):
    output = list(text)
    state = "code"
    index = 0

    while index < len(text):
        char = text[index]
        next_char = text[index + 1] if index + 1 < len(text) else ""

        if state == "line_comment":
            if char == "\n":
                state = "code"
            else:
                output[index] = " "
        elif state == "block_comment":
            if char == "*" and next_char == "/":
                output[index] = " "
                output[index + 1] = " "
                state = "code"
                index += 1
            elif char != "\n":
                output[index] = " "
        elif state in ("string", "character"):
            if char == "\\":
                output[index] = " "
                if next_char and next_char != "\n":
                    output[index + 1] = " "
                    index += 1
            elif (state == "string" and char == '"') or (
                state == "character" and char == "'"
            ):
                output[index] = " "
                state = "code"
            elif char != "\n":
                output[index] = " "
        elif char == "/" and next_char == "/":
            output[index] = " "
            output[index + 1] = " "
            state = "line_comment"
            index += 1
        elif char == "/" and next_char == "*":
            output[index] = " "
            output[index + 1] = " "
            state = "block_comment"
            index += 1
        elif char == '"':
            output[index] = " "
            state = "string"
        elif char == "'":
            output[index] = " "
            state = "character"

        index += 1

    return "".join(output)


def find_external_namespace_variables(source_text):
    variable_pattern = re.compile(
        r"^(?P<qualifiers>(?:(?:extern|static|inline|constexpr|const|"
        r"volatile|thread_local)\s+)*)"
        r"(?P<type>(?:(?:[A-Za-z_]\w*::)*[A-Za-z_]\w*)"
        r"(?:\s*<[\w\s:,<>*&]+>)?(?:\s*[*&])?)\s+"
        r"(?P<name>[A-Za-z_]\w*)"
        r"(?:\s*\[[^\]]*\])*\s*(?:=\s*[^;]*)?;\s*$"
    )
    code = strip_cpp_comments_and_literals(source_text)
    scopes = []
    pending = []
    symbols = []

    for line in code.splitlines():
        if all(scope == "namespace" for scope in scopes):
            match = variable_pattern.fullmatch(line.strip())
            if match:
                qualifiers = set(match.group("qualifiers").split())
                if (
                    "static" not in qualifiers
                    and "inline" not in qualifiers
                    and "constexpr" not in qualifiers
                    and not (
                        "const" in qualifiers
                        and "extern" not in qualifiers
                    )
                    and not (
                        "extern" in qualifiers
                        and "=" not in line
                    )
                ):
                    symbols.append(match.group("name"))

        for char in line:
            if char == "{":
                prefix = "".join(pending).strip()
                namespace = re.search(
                    r"\bnamespace(?:\s+([A-Za-z_]\w*(?:::\w+)*))?\s*$",
                    prefix,
                )
                if namespace and namespace.group(1):
                    scopes.append("namespace")
                elif namespace:
                    scopes.append("anonymous_namespace")
                else:
                    scopes.append("block")
                pending = []
            elif char == "}":
                if scopes:
                    scopes.pop()
                pending = []
            elif char == ";":
                pending = []
            else:
                pending.append(char)

    return symbols


def find_task_class_matches(text):
    return list(
        re.finditer(
            r"(?m)^[ \t]*class\s+(\w+)\s*:\s*public\s+"
            r"(?:\w+::)*Task\b[^{;]*\{",
            text,
        )
    )


def find_matching_brace(text, open_index):
    depth = 0
    state = "code"
    index = open_index

    while index < len(text):
        char = text[index]
        next_char = text[index + 1] if index + 1 < len(text) else ""

        if state == "line_comment":
            if char == "\n":
                state = "code"
        elif state == "block_comment":
            if char == "*" and next_char == "/":
                state = "code"
                index += 1
        elif state in ("string", "character"):
            if char == "\\":
                index += 1
            elif (state == "string" and char == '"') or (
                state == "character" and char == "'"
            ):
                state = "code"
        elif char == "/" and next_char == "/":
            state = "line_comment"
            index += 1
        elif char == "/" and next_char == "*":
            state = "block_comment"
            index += 1
        elif char == '"':
            state = "string"
        elif char == "'":
            state = "character"
        elif char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return index

        index += 1

    raise RuntimeError("Could not find matching closing brace")


def remove_extra_task_classes(header_text, primary_class):
    matches = find_task_class_matches(header_text)
    extra_classes = [
        match.group(1)
        for match in matches
        if match.group(1) != primary_class
    ]

    ranges = []
    for match in matches:
        if match.group(1) == primary_class:
            continue

        close_brace = find_matching_brace(header_text, match.end() - 1)
        end = close_brace + 1
        if end < len(header_text) and header_text[end] == ";":
            end += 1
        ranges.append((match.start(), end))

    for start, end in reversed(ranges):
        header_text = header_text[:start] + header_text[end:]

    return header_text, extra_classes


def remove_task_method_definitions(source_text, class_names):
    ranges = []

    for class_name in class_names:
        pattern = re.compile(
            rf"(?m)^[ \t]*(?=[A-Za-z_])[^;{{}}]*?"
            rf"\b{re.escape(class_name)}\s*(?:::\s*\w+)+\s*\("
        )

        for match in pattern.finditer(source_text):
            open_brace = source_text.find("{", match.end())
            semicolon = source_text.find(";", match.end())
            if open_brace < 0 or (
                semicolon >= 0 and semicolon < open_brace
            ):
                continue

            close_brace = find_matching_brace(source_text, open_brace)
            end = close_brace + 1
            if source_text[end:end + 2] == "\r\n":
                end += 2
            elif source_text[end:end + 1] == "\n":
                end += 1
            ranges.append((match.start(), end))

    for start, end in sorted(set(ranges), reverse=True):
        source_text = source_text[:start] + source_text[end:]

    return source_text


def replace_exact_word(text, old_word, new_word):
    return re.sub(
        rf"\b{re.escape(old_word)}\b",
        new_word,
        text,
    )


def update_include_guard(
    text,
    old_dir,
    new_dir,
):
    old_guard_part = re.sub(
        r"[^A-Za-z0-9]+", "_", old_dir
    ).strip("_").upper()
    new_guard_part = re.sub(
        r"[^A-Za-z0-9]+", "_", new_dir
    ).strip("_").upper()
    pattern = re.compile(
        r"(?m)^(#(?:ifndef|define)\s+)(MJPC_TASKS_[A-Z0-9_]+)$"
    )
    return pattern.sub(
        lambda match: match.group(1)
        + match.group(2).replace(old_guard_part, new_guard_part),
        text,
    )


def process_file(
    file_path,
    old_class,
    new_class,
    old_dir,
    new_dir,
    old_file_stem,
    new_file_stem,
):
    text = Path(file_path).read_text(
        encoding="utf-8",
        errors="ignore",
    )

    # Replace class names exactly
    text = replace_exact_word(
        text,
        old_class,
        new_class,
    )

    name_pattern = re.compile(
        rf"(std::string\s+(?:(?:[A-Za-z_][A-Za-z0-9_]*)::)*"
        rf"{re.escape(new_class)}::Name\(\)\s+const\s*\{{\s*return\s*)"
        r'"[^"\n]*"'
    )
    text = name_pattern.sub(
        lambda match: f'{match.group(1)}"{new_class}"',
        text,
        count=1,
    )

    # Fix include paths
    text = text.replace(
        f"mjpc/tasks/{old_dir}/",
        f"mjpc/tasks/{new_dir}/",
    )

    # Fix filenames
    text = text.replace(
        f"{old_file_stem}.h",
        f"{new_file_stem}.h",
    )

    text = text.replace(
        f"{old_file_stem}.cc",
        f"{new_file_stem}.cc",
    )

    # Fix XML paths
    text = text.replace(
        f"{old_dir}/task.xml",
        f"{new_dir}/task.xml",
    )

    text = re.sub(
        rf'(GetModelPath\(\s*"){re.escape(old_dir)}/',
        rf"\g<1>{new_dir}/",
        text,
    )

    # Fix include guards
    if file_path.suffix == ".h":
        text = update_include_guard(
            text,
            old_dir,
            new_dir,
        )

    Path(file_path).write_text(
        text,
        encoding="utf-8",
    )


def find_task_xml(source_dir, source_class, source_cc):
    source_cc = Path(source_cc)
    source_task = source_cc.parent
    task_xml = source_task / "task.xml"
    if task_xml.is_file():
        return Path("task.xml")

    source_text = source_cc.read_text(
        encoding="utf-8",
        errors="ignore",
    )
    xml_path_method = re.search(
        rf"\b{re.escape(source_class)}::XmlPath\(\)\s*const\s*\{{([^}}]*)\}}",
        source_text,
        re.DOTALL,
    )
    if not xml_path_method:
        raise RuntimeError(
            f"Could not find {source_class}::XmlPath() in {source_cc}, "
            "and the source task has no task.xml"
        )

    source_prefix = f"{source_dir}/"
    xml_paths = re.findall(
        r'GetModelPath\(\s*"([^"]+\.xml)"\s*\)',
        xml_path_method.group(1),
    )
    task_xml_paths = {
        xml_path[len(source_prefix):].replace("\\", "/")
        for xml_path in xml_paths
        if xml_path.startswith(source_prefix)
    }
    if len(task_xml_paths) != 1:
        raise RuntimeError(
            f"Expected one XML path under {source_dir} in "
            f"{source_class}::XmlPath(), found {len(task_xml_paths)}"
        )

    relative_path = Path(next(iter(task_xml_paths)))
    if not (source_task / relative_path).is_file():
        raise RuntimeError(
            f"Task XML referenced by {source_class}::XmlPath() not found:\n"
            f"{source_task / relative_path}"
        )
    return relative_path


def copy_task_model(repo_root, source_dir, target_dir, task_xml_path):
    task_xml_path = Path(task_xml_path)
    task_xml = task_xml_path.read_text(
        encoding="utf-8",
        errors="ignore",
    )
    include_pattern = re.compile(
        r'(<include\b[^>]*\bfile\s*=\s*)(["\'])([^"\']+)(\2)',
        re.IGNORECASE,
    )
    source_tasks = Path(repo_root) / "mjpc" / "tasks"
    build_tasks = Path(repo_root) / "build" / "mjpc" / "tasks"

    for match in include_pattern.finditer(task_xml):
        include_path = Path(match.group(3))
        if include_path.name.lower() == "common.xml":
            continue

        model_sources = (
            source_tasks / source_dir / include_path,
            build_tasks / source_dir / include_path,
        )
        model_source = next(
            (path.resolve() for path in model_sources if path.is_file()),
            None,
        )
        if model_source is None:
            if include_path.name.endswith("_modified.xml"):
                raise RuntimeError(
                    f"Model file not found for {include_path}. "
                    "Build the source task first, then rerun the copy."
                )
            continue

        model_name = f"{Path(target_dir).name}.xml"
        model_destination = task_xml_path.parent / model_name
        shutil.copy2(model_source, model_destination)

        updated_task_xml = (
            task_xml[:match.start(3)]
            + model_name
            + task_xml[match.end(3):]
        )
        task_xml_path.write_text(updated_task_xml, encoding="utf-8")
        print(f"Copied model XML : {model_source}")
        print(f"Renamed model to : {model_name}")
        return model_name

    return None


def update_tasks_cc(
    repo_root,
    task_dir,
    class_name,
    source_class,
):
    tasks_cc = os.path.join(
        repo_root,
        "mjpc",
        "tasks",
        "tasks.cc",
    )

    text = Path(tasks_cc).read_text(
        encoding="utf-8",
        errors="ignore",
    )

    task_file_stem = Path(task_dir).name
    include_line = f'#include "mjpc/tasks/{task_dir}/{task_file_stem}.h"'

    if include_line not in text:
        lines = text.splitlines()

        last_include = 0

        for i, line in enumerate(lines):
            if line.startswith("#include"):
                last_include = i

        lines.insert(
            last_include + 1,
            include_line,
        )

        text = "\n".join(lines)

    source_registration = re.search(
        rf"std::make_shared<((?:[A-Za-z_][A-Za-z0-9_]*::)*)"
        rf"{re.escape(source_class)}>\s*\(\s*\)",
        text,
    )
    if not source_registration:
        raise RuntimeError(
            f"Could not find registration for source task class "
            f"{source_class} in {tasks_cc}"
        )

    registration_line = (
        f"      std::make_shared<"
        f"{source_registration.group(1)}{class_name}>(),"
    )

    if registration_line not in text:
        marker = "return {"

        idx = text.find(marker)

        if idx < 0:
            raise RuntimeError(
                f"Could not find task registry in {tasks_cc}"
            )

        insert_pos = idx + len(marker)
        text = (
            text[:insert_pos]
            + "\n"
            + registration_line
            + text[insert_pos:]
        )

    Path(tasks_cc).write_text(
        text,
        encoding="utf-8",
    )

    print("Updated tasks.cc")


def update_cmake(
    repo_root,
    task_dir,
):
    cmake_path = os.path.join(
        repo_root,
        "mjpc",
        "CMakeLists.txt",
    )

    if not os.path.exists(cmake_path):
        print(
            "WARNING: mjpc/CMakeLists.txt not found"
        )
        return

    text = Path(cmake_path).read_text(
        encoding="utf-8",
        errors="ignore",
    )

    task_file_stem = Path(task_dir).name
    cc_entry = f"  tasks/{task_dir}/{task_file_stem}.cc"
    h_entry = f"  tasks/{task_dir}/{task_file_stem}.h"

    if cc_entry in text:
        print(
            f"{task_dir} already exists in CMake"
        )
        return

    marker = "  planners/planner.cc"

    if marker not in text:
        raise RuntimeError(
            "Could not find planners/planner.cc in CMakeLists.txt"
        )

    insertion = (
        f"{cc_entry}\n"
        f"{h_entry}\n"
    )

    text = text.replace(
        marker,
        insertion + marker,
        1,
    )

    Path(cmake_path).write_text(
        text,
        encoding="utf-8",
    )

    print(
        f"Added {task_dir} to CMakeLists.txt"
    )


def build_mjpc(repo_root):
    build_dir = Path(repo_root) / "build"
    print("\nBuilding the mjpc executable...")
    subprocess.run(
        [
            "cmake",
            "--build",
            str(build_dir),
            "--config",
            "Release",
            "--target",
            "mjpc",
        ],
        cwd=repo_root,
        check=True,
    )


def copy_task(
    repo_root,
    source_dir,
    target_dir,
    new_class,
    build=False,
):
    source_dir = normalize_task_dir(source_dir, "--source-dir")
    target_dir = normalize_task_dir(target_dir, "--dir")
    new_class = normalize_class_name(new_class)
    source_file_stem = Path(source_dir).name
    target_file_stem = Path(target_dir).name

    tasks_root = Path(repo_root) / "mjpc" / "tasks"
    src = tasks_root / source_dir
    dst = tasks_root / target_dir

    print(f"Source      : {src}")
    print(f"Destination : {dst}")

    if not os.path.exists(src):
        raise RuntimeError(
            f"Source task not found:\n{src}"
        )

    if os.path.exists(dst):
        raise RuntimeError(
            f"Target already exists:\n{dst}"
        )

    src_header = src / f"{source_file_stem}.h"
    if not src_header.is_file():
        raise RuntimeError(f"Source task header not found:\n{src_header}")

    old_class = find_class_name(src_header)
    source_cc = src / f"{source_file_stem}.cc"
    task_xml_relative_path = find_task_xml(
        source_dir,
        old_class,
        source_cc,
    )
    external_variables = []
    for source_file in src.rglob("*.cc"):
        external_variables.extend(
            (symbol, source_file)
            for symbol in find_external_namespace_variables(
                source_file.read_text(encoding="utf-8", errors="ignore")
            )
        )
    if external_variables:
        details = "\n".join(
            f"  {symbol} in {source_file}"
            for symbol, source_file in external_variables
        )
        raise RuntimeError(
            "Cannot copy task with externally linked namespace variables; "
            "the copied definitions would collide with the source task:\n"
            f"{details}\n"
            "Give these variables internal linkage (static or an anonymous "
            "namespace) before copying."
        )

    shutil.copytree(
        src,
        dst,
    )

    copy_task_model(
        repo_root,
        source_dir,
        target_dir,
        dst / task_xml_relative_path,
    )

    copied_header_text = Path(src_header).read_text(
        encoding="utf-8",
        errors="ignore",
    )
    _, extra_task_classes = remove_extra_task_classes(
        copied_header_text,
        old_class,
    )

    print(
        f"Detected class : {old_class}"
    )

    old_h = os.path.join(
        dst,
        f"{source_file_stem}.h",
    )

    new_h = os.path.join(
        dst,
        f"{target_file_stem}.h",
    )

    old_cc = os.path.join(
        dst,
        f"{source_file_stem}.cc",
    )

    new_cc = os.path.join(
        dst,
        f"{target_file_stem}.cc",
    )

    if os.path.exists(old_h):
        os.rename(
            old_h,
            new_h,
        )

    if os.path.exists(old_cc):
        os.rename(
            old_cc,
            new_cc,
        )

    for file_path in Path(dst).rglob("*"):
        if (
            file_path.is_file()
            and file_path.suffix
            in [".h", ".cc", ".xml"]
        ):
            process_file(
                file_path=file_path,
                old_class=old_class,
                new_class=new_class,
                old_dir=source_dir,
                new_dir=target_dir,
                old_file_stem=source_file_stem,
                new_file_stem=target_file_stem,
            )

    if extra_task_classes:
        copied_header = Path(new_h)
        header_text, _ = remove_extra_task_classes(
            copied_header.read_text(
                encoding="utf-8",
                errors="ignore",
            ),
            new_class,
        )
        copied_header.write_text(header_text, encoding="utf-8")

        for copied_implementation in Path(dst).rglob("*.cc"):
            implementation_text = remove_task_method_definitions(
                copied_implementation.read_text(
                    encoding="utf-8",
                    errors="ignore",
                ),
                extra_task_classes,
            )
            copied_implementation.write_text(
                implementation_text,
                encoding="utf-8",
            )

        for extra_class in extra_task_classes:
            print(f"Removed additional task class: {extra_class}")

    update_tasks_cc(
        repo_root,
        target_dir,
        new_class,
        old_class,
    )

    update_cmake(
        repo_root,
        target_dir,
    )

    if build:
        build_mjpc(repo_root)

    print()
    print("SUCCESS")
    print(
        f"Created task: {new_class}"
    )
    print(
        f"Folder      : {target_dir}"
    )
    if not build:
        print(
            "Build the GUI executable with: "
            "cmake --build build --config Release --target mjpc"
        )


def main():
    parser = argparse.ArgumentParser(
        description="Copy MJPC task"
    )

    parser.add_argument(
        "--source-dir",
        required=True,
    )

    parser.add_argument(
        "--name",
        required=True,
    )

    parser.add_argument(
        "--dir",
        required=True,
    )

    parser.add_argument(
        "--base",
        default=os.getcwd(),
    )

    parser.add_argument(
        "--build",
        action="store_true",
        help="Build the mjpc executable after creating the task",
    )

    args = parser.parse_args()

    copy_task(
        repo_root=args.base,
        source_dir=args.source_dir,
        target_dir=args.dir,
        new_class=args.name,
        build=args.build,
    )


if __name__ == "__main__":
    main()