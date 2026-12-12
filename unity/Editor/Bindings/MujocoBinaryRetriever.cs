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

using System;
using System.IO;
using System.Runtime.InteropServices;
using UnityEditor;
using UnityEditor.PackageManager;
using UnityEngine;

namespace Mujoco {
public class MujocoBinaryRetriever {

  [InitializeOnLoadMethod]
  static void SubscribeToEvent() {
    // This causes the method to be invoked after the Editor registers the new list of packages.
    Events.registeredPackages += RegisteredPackagesEventHandler;
  }

  static void RegisteredPackagesEventHandler(
      PackageRegistrationEventArgs packageRegistrationEventArgs) {
    foreach (var packageInfo in packageRegistrationEventArgs.added) {
      if (packageInfo.name.Equals("org.mujoco")) {
        var mujocoPath = packageInfo.assetPath;
        var resolvedPath = string.IsNullOrEmpty(packageInfo.resolvedPath)
            ? mujocoPath
            : packageInfo.resolvedPath;
        if (RuntimeInformation.IsOSPlatform(OSPlatform.OSX)) {
          if (AssetDatabase.LoadMainAssetAtPath(mujocoPath + "/mujoco.dylib") == null) {
            TryImportNativeLibrary(
                "/Applications/MuJoCo.app/Contents/Frameworks" +
                "/mujoco.framework/Versions/Current/libmujoco.4.1.1.dylib",
                resolvedPath,
                "mujoco.dylib");
          }
        } else if (RuntimeInformation.IsOSPlatform(OSPlatform.Linux)) {
          if (AssetDatabase.LoadMainAssetAtPath(mujocoPath + "/libmujoco.so") == null) {
            TryImportNativeLibrary(
                Environment.GetFolderPath(Environment.SpecialFolder.UserProfile) +
                "/.mujoco/mujoco-4.1.1/lib/libmujoco.so.4.1.1",
                resolvedPath,
                "libmujoco.so");
          }
        } else {
          if (AssetDatabase.LoadMainAssetAtPath(mujocoPath + "/mujoco.dll") == null) {
            TryImportNativeLibrary(
                Environment.GetFolderPath(Environment.SpecialFolder.UserProfile) +
                "\\MuJoCo\\bin\\mujoco.dll",
                resolvedPath,
                "mujoco.dll");
          }
        }
      }
    }
  }

  public static bool TryImportNativeLibrary(
      string sourceFilePath,
      string targetDirectoryPath,
      string targetFileName,
      bool refreshAssetDatabase = true) {
    if (string.IsNullOrEmpty(targetDirectoryPath) || !Directory.Exists(targetDirectoryPath)) {
      return false;
    }

    var targetFilePath = Path.Combine(targetDirectoryPath, targetFileName);
    var changed = false;

    if (!File.Exists(targetFilePath)) {
      if (string.IsNullOrEmpty(sourceFilePath) || !File.Exists(sourceFilePath)) {
        return false;
      }
      File.Copy(sourceFilePath, targetFilePath);
      changed = true;
    }

    var metaFilePath = targetFilePath + ".meta";
    if (!File.Exists(metaFilePath)) {
      WritePluginMetaFile(metaFilePath);
      changed = true;
    }

    if (changed && refreshAssetDatabase) {
      AssetDatabase.Refresh();
    }

    return changed;
  }

  public static void WritePluginMetaFile(string metaFilePath) {
    var guid = Guid.NewGuid().ToString("N");
    File.WriteAllText(
        metaFilePath,
        $"fileFormatVersion: 2\n" +
        $"guid: {guid}\n" +
        $"PluginImporter:\n" +
        $"  serializedVersion: 2\n");
  }
}
}
