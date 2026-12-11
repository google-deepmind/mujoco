// Copyright 2019 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

using System.IO;
using NUnit.Framework;
using UnityEditor;
using UnityEditor.PackageManager;

namespace Mujoco {
[TestFixture]
public class MujocoBinaryRetrieverTests {
  private string _tempDir;

  [SetUp]
  public void SetUp() {
    _tempDir = Path.Combine(Path.GetTempPath(), "MujocoBinaryRetrieverTests_" + Path.GetRandomFileName());
    Directory.CreateDirectory(_tempDir);
  }

  [TearDown]
  public void TearDown() {
    if (Directory.Exists(_tempDir)) {
      Directory.Delete(_tempDir, recursive: true);
    }
  }

  [Test]
  public void MissingSourceBinaryReturnsFalseWithoutCreatingMeta() {
    var missingSource = Path.Combine(_tempDir, "nonexistent.dll");
    var targetDir = Path.Combine(_tempDir, "pkg");
    Directory.CreateDirectory(targetDir);

    var imported = MujocoBinaryRetriever.TryImportNativeLibrary(
        missingSource, targetDir, "mujoco.dll", refreshAssetDatabase: false);

    Assert.That(imported, Is.False);
    Assert.That(File.Exists(Path.Combine(targetDir, "mujoco.dll")), Is.False);
    Assert.That(File.Exists(Path.Combine(targetDir, "mujoco.dll.meta")), Is.False);
  }

  [Test]
  public void CopiesBinaryAndCreatesPluginImporterMetaFile() {
    var sourceFile = Path.Combine(_tempDir, "source_mujoco.dll");
    File.WriteAllBytes(sourceFile, new byte[] { 0x4D, 0x5A });
    var targetDir = Path.Combine(_tempDir, "pkg");
    Directory.CreateDirectory(targetDir);

    var imported = MujocoBinaryRetriever.TryImportNativeLibrary(
        sourceFile, targetDir, "mujoco.dll", refreshAssetDatabase: false);

    var copiedFile = Path.Combine(targetDir, "mujoco.dll");
    var metaFile = copiedFile + ".meta";
    Assert.That(imported, Is.True);
    Assert.That(File.Exists(copiedFile), Is.True);
    Assert.That(File.Exists(metaFile), Is.True);
    var metaContents = File.ReadAllText(metaFile);
    Assert.That(metaContents, Does.Contain("fileFormatVersion: 2"));
    Assert.That(metaContents, Does.Contain("guid: "));
    Assert.That(metaContents, Does.Contain("PluginImporter:"));

    // Second invocation is a no-op and preserves the existing GUID.
    var secondImport = MujocoBinaryRetriever.TryImportNativeLibrary(
        sourceFile, targetDir, "mujoco.dll", refreshAssetDatabase: false);
    Assert.That(secondImport, Is.False);
    Assert.That(File.ReadAllText(metaFile), Is.EqualTo(metaContents));
  }

  [Test]
  public void ExistingBinaryWithoutMetaGeneratesMetaWithoutThrowing() {
    var targetDir = Path.Combine(_tempDir, "pkg");
    Directory.CreateDirectory(targetDir);
    var existingBinary = Path.Combine(targetDir, "mujoco.dll");
    File.WriteAllBytes(existingBinary, new byte[] { 0x4D, 0x5A });

    var imported = MujocoBinaryRetriever.TryImportNativeLibrary(
        Path.Combine(_tempDir, "missing_source.dll"),
        targetDir,
        "mujoco.dll",
        refreshAssetDatabase: false);

    Assert.That(imported, Is.True);
    Assert.That(File.Exists(existingBinary + ".meta"), Is.True);
  }

  [Test]
  public void GeneratedMetaImportsAsPluginInPackageFolder() {
    var pkgInfo = UnityEditor.PackageManager.PackageInfo.FindForAssetPath("Packages/org.mujoco");
    Assert.That(pkgInfo, Is.Not.Null);

    var sourceFile = Path.Combine(_tempDir, "dummy_native.dll");
    File.WriteAllBytes(sourceFile, new byte[] { 0x4D, 0x5A });
    const string testPluginName = "mujoco_meta_test_dummy.dll";
    var targetFile = Path.Combine(pkgInfo.resolvedPath, testPluginName);
    var targetMeta = targetFile + ".meta";

    try {
      var imported = MujocoBinaryRetriever.TryImportNativeLibrary(
          sourceFile, pkgInfo.resolvedPath, testPluginName, refreshAssetDatabase: true);
      Assert.That(imported, Is.True);

      var assetPath = "Packages/org.mujoco/" + testPluginName;
      var importer = AssetImporter.GetAtPath(assetPath);
      Assert.That(importer, Is.InstanceOf<PluginImporter>());
    } finally {
      if (File.Exists(targetFile)) {
        File.Delete(targetFile);
      }
      if (File.Exists(targetMeta)) {
        File.Delete(targetMeta);
      }
      AssetDatabase.Refresh();
    }
  }
}
}
