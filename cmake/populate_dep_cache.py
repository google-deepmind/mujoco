#!/usr/bin/env python3
# Copyright 2026 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Populates a local dependency cache for offline MuJoCo CMake builds.

Parses MuJoCo's CMake dependency declarations and downloads the corresponding
source tarballs into an output directory suitable for passing via
`-DMUJOCO_CMAKE_DEP_CACHE=<output_dir>`.
"""

import argparse
from collections.abc import Sequence
import os
import pathlib
import re
import shutil
import sys
import tempfile
import urllib.parse
import urllib.request

# OpenUSD source tarball and oneTBB archives consumed by
# cmake/third_party_deps/openusd/CMakeLists.txt. Keep in sync with that file.
OPENUSD_EXTRA_ARCHIVES: tuple[tuple[str, str], ...] = (
    (
        "openusd-v25.11.tar.gz",
        "https://github.com/PixarAnimationStudios/USD/archive/refs/tags/v25.11.tar.gz",
    ),
    (
        "v2020.3.1.zip",
        "https://github.com/oneapi-src/oneTBB/archive/refs/tags/v2020.3.1.zip",
    ),
    (
        "v2020.3.zip",
        "https://github.com/oneapi-src/oneTBB/archive/refs/tags/v2020.3.zip",
    ),
    (
        "tbb-2020.3-win.zip",
        "https://github.com/oneapi-src/oneTBB/releases/download/v2020.3/tbb-2020.3-win.zip",
    ),
    (
        "v2021.12.0.zip",
        "https://github.com/oneapi-src/oneTBB/archive/refs/tags/v2021.12.0.zip",
    ),
)


class FileStore:
  """Filesystem abstraction supporting local paths and custom backends."""

  def exists(self, path: str) -> bool:
    return os.path.exists(path)

  def read_text(self, path: str) -> str:
    with open(path, "r", encoding="utf-8") as f:
      return f.read()

  def list_dir(self, path: str) -> list[str]:
    return os.listdir(path)

  def makedirs(self, path: str) -> None:
    os.makedirs(path, exist_ok=True)

  def copy_from_local(self, local_path: str, dest_path: str) -> None:
    parent = os.path.dirname(dest_path)
    if parent:
      self.makedirs(parent)
    tmp_dest = None
    try:
      with tempfile.NamedTemporaryFile(
          dir=parent or ".", prefix=".tmp-", delete=False
      ) as tmp_file:
        tmp_dest = tmp_file.name
        with open(local_path, "rb") as src_file:
          shutil.copyfileobj(src_file, tmp_file)
      os.replace(tmp_dest, dest_path)
      tmp_dest = None
    finally:
      if tmp_dest and os.path.exists(tmp_dest):
        os.remove(tmp_dest)

  def remove(self, path: str) -> None:
    os.remove(path)


LOCAL_STORE = FileStore()


def _strip_quotes(value: str) -> str:
  if len(value) >= 2 and value[0] == '"' and value[-1] == '"':
    return value[1:-1]
  return value


def parse_cmake_content(content: str) -> list[dict[str, str]]:
  """Parses CMake source text for dependencies that need to be fetched."""
  # Drop line comments so commented-out examples or inline annotations do not
  # interfere with variable or keyword matching.
  uncommented = re.sub(r"#[^\n]*", "", content)

  # Parse set(VAR VAL ...) blocks for variable resolution (e.g., GIT_TAG).
  vars_map: dict[str, str] = {}
  for match in re.finditer(
      r"\bset\(\s*([a-zA-Z0-9_]+)\s+([^)]+)\)", uncommented, re.DOTALL
  ):
    var_name = match.group(1)
    tokens = match.group(2).strip().split()
    if tokens:
      vars_map[var_name] = _strip_quotes(tokens[0])

  # Parse findorfetch, fetchpackage, and FetchContent_Declare blocks.
  deps: list[dict[str, str]] = []
  block_pattern = re.compile(
      r"\b(findorfetch|fetchpackage|FetchContent_Declare)\s*\(([^)]+)\)",
      re.DOTALL | re.IGNORECASE,
  )
  for match in block_pattern.finditer(uncommented):
    macro_name = match.group(1).lower()
    block_content = match.group(2)

    lib_name = None
    if macro_name == "fetchcontent_declare":
      tokens = block_content.strip().split()
      if tokens:
        lib_name = tokens[0].strip()
    else:
      lib_match = re.search(
          r"\bLIBRARY_NAME\s+([^\s]+)", block_content, re.IGNORECASE
      )
      if lib_match:
        lib_name = lib_match.group(1).strip()
      else:
        pkg_match = re.search(
            r"\bPACKAGE_NAME\s+([^\s]+)", block_content, re.IGNORECASE
        )
        if pkg_match:
          lib_name = pkg_match.group(1).strip()

    if not lib_name:
      continue
    lib_name = _strip_quotes(lib_name)

    repo_url = None
    repo_match = re.search(
        r"\bGIT_REPO\s+([^\s]+)", block_content, re.IGNORECASE
    )
    if not repo_match:
      repo_match = re.search(
          r"\bGIT_REPOSITORY\s+([^\s]+)", block_content, re.IGNORECASE
      )
    if repo_match:
      repo_url = _strip_quotes(repo_match.group(1).strip())

    tag = None
    tag_match = re.search(r"\bGIT_TAG\s+([^\s]+)", block_content, re.IGNORECASE)
    if tag_match:
      tag = _strip_quotes(tag_match.group(1).strip())
      if tag.startswith("${") and tag.endswith("}"):
        var_name = tag[2:-1]
        tag = vars_map.get(var_name, tag)

    if lib_name and repo_url and tag:
      deps.append({"name": lib_name, "repo": repo_url, "tag": tag})

  return deps


def parse_cmake_file(
    filepath: str, store: FileStore = LOCAL_STORE
) -> list[dict[str, str]]:
  """Parses a CMake file for dependencies that need to be fetched."""
  if not store.exists(filepath):
    print(f"Warning: {filepath} not found, skipping.")
    return []
  print(f"\nParsing dependencies from: {filepath}")
  deps = parse_cmake_content(store.read_text(filepath))
  for dep in deps:
    print(f"Found dep: {dep['name']}@{dep['tag']} ({dep['repo']})")
  return deps


def collect_cmake_deps(
    mujoco_dir: str,
    *,
    extra_cmake_files: Sequence[str] = (),
    store: FileStore = LOCAL_STORE,
) -> list[dict[str, str]]:
  """Collects deduplicated CMake dependencies across the MuJoCo source tree."""
  all_deps: list[dict[str, str]] = []

  deps_dir = os.path.join(mujoco_dir, "cmake", "third_party_deps")
  if store.exists(deps_dir):
    for filename in sorted(store.list_dir(deps_dir)):
      if filename.endswith(".cmake"):
        all_deps.extend(
            parse_cmake_file(os.path.join(deps_dir, filename), store=store)
        )

  all_deps.extend(
      parse_cmake_file(
          os.path.join(mujoco_dir, "cmake", "MujocoDependencies.cmake"),
          store=store,
      )
  )

  usd_cmake_path = os.path.join(
      mujoco_dir, "src", "experimental", "usd", "CMakeLists.txt"
  )
  if store.exists(usd_cmake_path):
    all_deps.extend(parse_cmake_file(usd_cmake_path, store=store))

  py_cmake_path = os.path.join(mujoco_dir, "python", "mujoco", "CMakeLists.txt")
  if store.exists(py_cmake_path):
    all_deps.extend(parse_cmake_file(py_cmake_path, store=store))

  for extra_path in extra_cmake_files:
    all_deps.extend(parse_cmake_file(extra_path, store=store))

  unique_deps: dict[tuple[str, str], dict[str, str]] = {}
  for dep in all_deps:
    if dep["name"] == "mujoco":
      continue
    key = (dep["name"], dep["tag"])
    if key not in unique_deps:
      unique_deps[key] = dep

  return list(unique_deps.values())


def build_tarball_url(repo_url: str, version: str) -> str:
  """Constructs a source archive download URL for GitHub or GitLab repos."""
  base_url = repo_url.rstrip("/")
  if base_url.endswith(".git"):
    base_url = base_url[:-4]

  if urllib.parse.urlparse(base_url).hostname == "gitlab.com":
    repo_name = base_url.rsplit("/", 1)[-1]
    return f"{base_url}/-/archive/{version}/{repo_name}-{version}.tar.gz"
  return f"{base_url}/archive/{version}.tar.gz"


class _HttpsOnlyRedirectHandler(urllib.request.HTTPRedirectHandler):
  """Rejects HTTP redirects targeting non-HTTPS URLs."""

  def redirect_request(self, req, fp, code, msg, headers, newurl):
    _validate_https_url(newurl)
    return super().redirect_request(req, fp, code, msg, headers, newurl)


def _validate_https_url(url: str) -> None:
  parsed = urllib.parse.urlparse(url)
  if parsed.scheme != "https" or not parsed.netloc:
    raise ValueError(f"Only https:// URLs are allowed, got: {url!r}")


def _is_safe_archive_name(name: str) -> bool:
  return (
      bool(name)
      and name not in (".", "..")
      and "/" not in name
      and "\\" not in name
      and ".." not in name
      and os.path.basename(name) == name
  )


def download_url(url: str, dest_path: str, timeout: int = 60) -> bool:
  """Downloads an HTTPS URL to a local file path."""
  print(f"Downloading {url} to {dest_path}...")
  try:
    _validate_https_url(url)
    opener = urllib.request.build_opener(_HttpsOnlyRedirectHandler())
    with opener.open(url, timeout=timeout) as response:
      with open(dest_path, "wb") as out_file:
        shutil.copyfileobj(response, out_file)
    print("Success.")
    return True
  except Exception as e:  # pylint: disable=broad-except
    print(f"Failed to download {url}: {e}")
    return False


def download_tarball(repo_url: str, version: str, dest_path: str) -> bool:
  """Downloads a git repository archive tarball for the given tag or commit."""
  return download_url(build_tarball_url(repo_url, version), dest_path)


def copy_to_store(
    local_path: str, dest_path: str, store: FileStore = LOCAL_STORE
) -> bool:
  """Copies a local file to dest_path via store, creating parent dirs."""
  print(f"Copying {local_path} to {dest_path}...")
  try:
    store.copy_from_local(local_path, dest_path)
    return True
  except Exception as e:  # pylint: disable=broad-except
    print(f"Failed to copy to {dest_path}: {e}")
    return False


def prune_directory(
    dest_dir: str,
    expected_files: set[str],
    *,
    prune: bool = False,
    suffix: str | None = None,
    store: FileStore = LOCAL_STORE,
) -> list[str]:
  """Lists or removes obsolete files in dest_dir not in expected_files."""
  if not store.exists(dest_dir):
    return []
  actual_files = set(store.list_dir(dest_dir))
  if suffix:
    actual_files = {f for f in actual_files if f.endswith(suffix)}
  obsolete_files = sorted(actual_files - expected_files)
  if not obsolete_files:
    return []

  print(f"\nObsolete cached files in {dest_dir}:")
  for filename in obsolete_files:
    filepath = os.path.join(dest_dir, filename)
    if prune:
      print(f"  Removing obsolete file: {filename}")
      try:
        store.remove(filepath)
      except Exception as e:  # pylint: disable=broad-except
        print(f"  Failed to remove {filename}: {e}")
    else:
      print(f"  {filename}")
  if not prune:
    print("Run with --prune to remove obsolete files from the cache.")
  return obsolete_files


def populate_cmake_deps(
    mujoco_dir: str,
    output_dir: str,
    *,
    include_usd: bool = False,
    prune: bool = False,
    dry_run: bool = False,
    extra_cmake_files: Sequence[str] = (),
    store: FileStore = LOCAL_STORE,
) -> int:
  """Populates CMake dependency tarballs in output_dir.

  Returns:
    Number of failed downloads or copies (0 on success).
  """
  if not dry_run:
    try:
      store.makedirs(output_dir)
    except Exception as e:  # pylint: disable=broad-except
      print(f"Failed to create destination directory {output_dir}: {e}")
      return 1

  deps = collect_cmake_deps(
      mujoco_dir, extra_cmake_files=extra_cmake_files, store=store
  )
  archives: list[tuple[str, str, str]] = []
  for dep in deps:
    archive_name = f"{dep['name']}-{dep['tag']}.tar.gz"
    archives.append((
        archive_name,
        build_tarball_url(dep["repo"], dep["tag"]),
        f"{dep['name']} version {dep['tag']}",
    ))
  if include_usd:
    for archive_name, archive_url in OPENUSD_EXTRA_ARCHIVES:
      archives.append((archive_name, archive_url, archive_name))

  failures = 0
  expected_files: set[str] = set()

  print("\nDownloading CMake dependencies ...")
  with tempfile.TemporaryDirectory() as tmpdir:
    for archive_name, url, label in archives:
      if not _is_safe_archive_name(archive_name):
        print(
            f"Error: Refusing unsafe archive filename {archive_name!r}",
            file=sys.stderr,
        )
        failures += 1
        continue

      if archive_name.endswith(".tar.gz"):
        expected_files.add(archive_name)

      dest_file = os.path.join(output_dir, archive_name)
      if store.exists(dest_file):
        print(f"{label} already cached at {dest_file}")
        continue

      if dry_run:
        print(f"[dry-run] Would download {url} -> {dest_file}")
        continue

      temp_file = os.path.join(tmpdir, f"download-{archive_name}")
      if download_url(url, temp_file):
        try:
          if not copy_to_store(temp_file, dest_file, store=store):
            failures += 1
        finally:
          if os.path.exists(temp_file):
            os.remove(temp_file)
      else:
        failures += 1

  if not dry_run:
    prune_directory(
        output_dir, expected_files, prune=prune, suffix=".tar.gz", store=store
    )
  return failures


def _build_arg_parser() -> argparse.ArgumentParser:
  default_mujoco_dir = str(pathlib.Path(__file__).resolve().parent.parent)
  parser = argparse.ArgumentParser(
      description=(
          "Populate a local dependency cache for offline MuJoCo CMake builds"
          " (-DMUJOCO_CMAKE_DEP_CACHE=<output_dir>)."
      )
  )
  parser.add_argument(
      "--mujoco-dir",
      "--mujoco_dir",
      dest="mujoco_dir",
      default=default_mujoco_dir,
      help="Path to the MuJoCo repository root (default: %(default)s).",
  )
  parser.add_argument(
      "--output-dir",
      "--output_dir",
      dest="output_dir",
      required=True,
      help="Directory where dependency tarballs will be written.",
  )
  parser.add_argument(
      "--include-usd",
      "--include_usd",
      dest="include_usd",
      action="store_true",
      help=(
          "Also download OpenUSD and oneTBB archives (~150+ MB) required for"
          " offline MUJOCO_WITH_USD=ON builds."
      ),
  )
  parser.add_argument(
      "--prune",
      action="store_true",
      help="Remove cached .tar.gz archives no longer referenced by CMake.",
  )
  parser.add_argument(
      "--dry-run",
      "--dry_run",
      dest="dry_run",
      action="store_true",
      help="Print dependencies that would be downloaded without fetching them.",
  )
  return parser


def main(argv: Sequence[str] | None = None) -> int:
  args = _build_arg_parser().parse_args(argv)
  mujoco_dir = os.path.abspath(args.mujoco_dir)
  output_dir = os.path.abspath(args.output_dir)
  print(f"Using MuJoCo directory: {mujoco_dir}")
  failures = populate_cmake_deps(
      mujoco_dir,
      output_dir,
      include_usd=args.include_usd,
      prune=args.prune,
      dry_run=args.dry_run,
  )
  if failures:
    print(f"Completed with {failures} failure(s).", file=sys.stderr)
    return 1
  return 0


if __name__ == "__main__":
  sys.exit(main())
