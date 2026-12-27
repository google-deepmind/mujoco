// Copyright 2022 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MUJOCO_PYTHON_SERIALIZATION_H_
#define MUJOCO_PYTHON_SERIALIZATION_H_

#include <cstddef>
#include <cstring>
#include <type_traits>

#include <mujoco/mjtype.h>

namespace mujoco::python::_impl {

// For now, the serialization format is architecture- and version-dependent:
// It assumes that the writer and the reader have the same endianess, same
// numeric value sizes and same struct definitions.
// It is not safe to load serialized data from another version of MuJoCo or from
// a machine with a different architecture.

static_assert(sizeof(char) == 1);
static_assert(sizeof(int) == 4);
static_assert((std::is_same_v<mjtNum, float> && sizeof(mjtNum) == 4) ||
              (std::is_same_v<mjtNum, double> && sizeof(mjtNum) == 8));

// Writes directly into a caller-owned pre-sized byte buffer.
class ByteWriter {
 public:
  ByteWriter(char* data, std::size_t size)
      : data_(data), size_(size), failed_(data == nullptr && size > 0) {}

  void WriteChar(char c) { WriteRaw(&c, 1); }

  void WriteInt(std::size_t i) { WriteRaw(&i, sizeof(std::size_t)); }

  void WriteBytes(const void* src, std::size_t nbytes) {
    // Start by writing nbytes itself, so it can be validated at the time of
    // reading.
    if (!src && nbytes > 0) {
      failed_ = true;
      return;
    }
    WriteInt(nbytes);
    if (nbytes > 0) {
      WriteRaw(src, nbytes);
    }
  }

  void WriteZeroBytes(std::size_t nbytes) {
    WriteInt(nbytes);
    if (nbytes > 0) {
      char* dst = Advance(nbytes);
      if (dst) {
        std::memset(dst, 0, nbytes);
      }
    }
  }

  // Reserves `nbytes` bytes for an in-place write (e.g. mj_saveModel) and
  // returns a pointer to the slice, or nullptr if out of bounds.
  char* Advance(std::size_t nbytes) {
    if (failed_ || nbytes > size_ - pos_) {
      failed_ = true;
      return nullptr;
    }
    char* out = data_ + pos_;
    pos_ += nbytes;
    return out;
  }

  std::size_t pos() const { return pos_; }
  bool fail() const { return failed_; }

 private:
  void WriteRaw(const void* src, std::size_t nbytes) {
    char* dst = Advance(nbytes);
    if (dst && nbytes > 0) {
      std::memcpy(dst, src, nbytes);
    }
  }

  char* data_;
  std::size_t size_;
  std::size_t pos_ = 0;
  bool failed_ = false;
};

// Bounds-checked reader directly over a caller-owned byte buffer.
class ByteReader {
 public:
  ByteReader(const char* data, std::size_t size)
      : data_(data), size_(size), failed_(data == nullptr && size > 0) {}

  char ReadChar() {
    char c = '\0';
    ReadRaw(&c, 1);
    return c;
  }

  std::size_t ReadInt() {
    std::size_t i = 0;
    ReadRaw(&i, sizeof(std::size_t));
    return i;
  }

  // Returns a non-owning pointer to a length-prefixed slice matching `nbytes`,
  // or nullptr and sets fail() on mismatch or truncation.
  const char* ReadBytesView(std::size_t nbytes) {
    std::size_t actual_nbytes = ReadInt();
    if (failed_ || actual_nbytes != nbytes || nbytes > remaining()) {
      failed_ = true;
      return nullptr;
    }
    const char* out = data_ + pos_;
    pos_ += nbytes;
    return out;
  }

  void ReadBytes(void* dest, std::size_t nbytes) {
    const char* src = ReadBytesView(nbytes);
    if (src && nbytes > 0) {
      if (!dest) {
        failed_ = true;
        return;
      }
      std::memcpy(dest, src, nbytes);
    }
  }

  void ReadRaw(void* dest, std::size_t nbytes) {
    if (failed_ || nbytes > remaining()) {
      failed_ = true;
      return;
    }
    if (nbytes > 0) {
      if (!dest) {
        failed_ = true;
        return;
      }
      std::memcpy(dest, data_ + pos_, nbytes);
      pos_ += nbytes;
    }
  }

  void set_fail() { failed_ = true; }
  bool fail() const { return failed_; }
  std::size_t remaining() const { return size_ - pos_; }

 private:
  const char* data_;
  std::size_t size_;
  std::size_t pos_ = 0;
  bool failed_ = false;
};

}  // namespace mujoco::python::_impl

#endif  // MUJOCO_PYTHON_SERIALIZATION_H_
