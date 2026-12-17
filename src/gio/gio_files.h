#pragma once

// Filesystem helpers using Win32 APIs (C++14 build).

#include <string>
#include <vector>

namespace gio {

/// Regular files in `directory`, sorted by name.
bool listFiles(const std::string& directory, std::vector<std::string>* out, std::string* error);

/// True when the path names an existing directory.
bool isDirectory(const std::string& path);

/// True when the path names an existing regular file.
bool isFile(const std::string& path);

/// Image files in a directory, filtered by extension and sorted.
bool listImages(const std::string& directory, std::vector<std::string>* out, std::string* error);

/// `.bag` files in a directory, in playback order.
bool listBagFiles(const std::string& directory, std::vector<std::string>* out, std::string* error);

/// Timestamp in seconds parsed from an image file name.
double stampFromFileName(const std::string& path, bool* looked_like_time);

/// One line of a manifest: a stamp and an image path.
struct ManifestRow {
  double stamp = 0.0;
  std::string path;
};

/// Read a `<stamp> <path>` manifest, resolving relative paths against `root`.
bool readManifest(const std::string& manifest, const std::string& root, std::vector<ManifestRow>* out,
                  std::string* error);

/// Path of the running executable.
std::string executablePath();

/// Read every line of a text file, `#` comments and blank lines dropped.
bool readLines(const std::string& path, std::vector<std::string>* out, std::string* error);

}  // namespace gio
